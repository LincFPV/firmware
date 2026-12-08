#include "PicoWBluetooth.h"

#ifdef MESHTASTIC_PICOW_BLE

#include "BluetoothCommon.h"
#include "BluetoothStatus.h"
#include "PowerFSM.h"
#include "concurrency/OSThread.h"
#include "freertosinc.h"
#include "main.h"
#include "mesh/NodeDB.h"
#include "mesh/PhoneAPI.h"
#include "mesh/Throttle.h"
#include "mesh/mesh-pb-constants.h"

#include <algorithm>
#include <btstack.h>
#include <cstring>
#include <lwip_wrap.h> // lwip_callback(): runs a function on the LWIP task, which also runs BTstack

#ifndef __FREERTOS
#error "PicoWBluetooth needs the FreeRTOS build of arduino-pico: BTstack runs on its LWIP task"
#endif

// BTstack runs on the LWIP task (bt*() get there via lwip_callback()). It meets the main loop only in `shared`, under a
// critical section rather than a Lock so the LWIP task never waits on the main loop. Callbacks never log.

namespace
{

constexpr size_t TO_RADIO_SLOTS = 4;
// Deep enough that a phone streaming the config (about one read per connection event) rarely finds it empty
constexpr size_t FROM_RADIO_SLOTS = 6;
constexpr size_t LOG_SLOTS = 4;

constexpr uint16_t ADV_INTERVAL_MIN = 0x00A0; // 100 ms in 0.625 ms units
constexpr uint16_t ADV_INTERVAL_MAX = 0x00F4; // 152.5 ms
constexpr uint32_t RSSI_POLL_MS = 5000;
constexpr uint32_t LOG_BACKOFF_MS = 250;

// Connection parameters in 1.25 ms interval and 10 ms timeout units, as NimbleBluetooth requests them
struct ConnParams {
    uint16_t minInterval, maxInterval, latency, timeout;
};
constexpr ConnParams HIGH_THROUGHPUT = {6, 12, 0, 600}; // while the phone downloads the config
constexpr ConnParams LOW_POWER = {24, 40, 2, 600};

enum : uint32_t {
    EV_PASSKEY = 1u << 0,
    EV_PASSKEY_CANCEL = 1u << 1,
    EV_PAIRED = 1u << 2,
    EV_PAIR_FAILED = 1u << 3,
};

struct CriticalSection {
    CriticalSection() { taskENTER_CRITICAL(); }
    ~CriticalSection() { taskEXIT_CRITICAL(); }
    CriticalSection(const CriticalSection &) = delete;
    CriticalSection &operator=(const CriticalSection &) = delete;
};

template <size_t N, size_t SIZE> struct Ring {
    struct Slot {
        uint32_t generation;
        uint16_t len;
        uint8_t data[SIZE];
    };
    Slot slots[N];
    size_t head = 0;
    size_t count = 0;

    bool push(uint32_t generation, const uint8_t *data, size_t len)
    {
        if (count == N || len > SIZE)
            return false;
        Slot &slot = slots[(head + count) % N];
        slot.generation = generation;
        slot.len = len;
        memcpy(slot.data, data, len);
        count++;
        return true;
    }
    Slot *front() { return count ? &slots[head] : nullptr; }
    void pop()
    {
        head = (head + 1) % N;
        count--;
    }
    void clear() { head = count = 0; }
};

struct Shared {
    uint32_t generation = 0; // bumped on every connect and disconnect
    bool linkUp = false;
    bool readStarved = false; // the phone read FromRadio while the queue was empty
    uint32_t events = 0;
    uint32_t passkey = 0;
    uint8_t pairingStatus = 0;
    bool haveAddr = false;
    uint8_t addr[6] = {};
    Ring<TO_RADIO_SLOTS, MAX_TO_FROM_RADIO_SIZE> toRadio;
    Ring<FROM_RADIO_SLOTS, MAX_TO_FROM_RADIO_SIZE> fromRadio;
    Ring<LOG_SLOTS, meshtastic_LogRecord_size> logs;
};
Shared shared;

// Plain reads for the status calls; written by the BTstack side
volatile bool linkIsUp = false;
volatile int8_t linkRssi = 0;

// Requests from the PicoWBluetooth methods, applied by the main-loop thread
volatile bool bleEnabled = false;
volatile bool advertisingRequested = true;
volatile bool deinitRequested = false;
volatile bool batteryKnown = false;
volatile uint8_t batteryRequested = 0;
volatile bool workPending = false;

void wakeMain();

// BTstack side: LWIP task only

hci_con_handle_t conHandle = HCI_CON_HANDLE_INVALID;
bool advertisingWanted = false;
bool requirePasskey = true;
uint16_t toRadioHandle, fromRadioHandle, fromNumHandle, logRadioHandle, batteryHandle, serviceChangedHandle;
uint16_t fromNumCccd, logRadioCccd, batteryCccd, serviceChangedCccd;
bool fromNumNotifyPending, batteryNotifyPending;
uint32_t fromNumValue;
uint8_t batteryValue;
uint8_t currentRead[MAX_TO_FROM_RADIO_SIZE]; // the FromRadio packet being read, possibly over several Read Blobs
uint16_t currentReadLen;
uint8_t prepared[MAX_TO_FROM_RADIO_SIZE]; // a long ToRadio write, assembled from Prepare Writes
uint16_t preparedLen;
uint8_t lastToRadio[MAX_TO_FROM_RADIO_SIZE];
uint16_t lastToRadioLen;
bool logBackoff;
uint32_t logBackoffStart;
uint8_t advData[31];
uint8_t scanData[31]; // gap_*_set_data() keep the pointer, so these must outlive the call
btstack_packet_callback_registration_t hciRegistration, smRegistration;

void updateAdvertising()
{
    // One phone at a time: the PhoneAPI session belongs to the connected one
    gap_advertisements_enable(advertisingWanted && conHandle == HCI_CON_HANDLE_INVALID);
}

uint16_t *cccdFor(uint16_t handle)
{
    // att_db_util puts each characteristic's CCCD right after its value
    if (handle == fromNumHandle + 1)
        return &fromNumCccd;
    if (handle == logRadioHandle + 1)
        return &logRadioCccd;
    if (handle == batteryHandle + 1)
        return &batteryCccd;
    if (handle == serviceChangedHandle + 1)
        return &serviceChangedCccd;
    return nullptr;
}

// A phone connected or went away: whatever was queued belonged to the old link
void linkChanged(bool up)
{
    fromNumCccd = logRadioCccd = batteryCccd = serviceChangedCccd = 0;
    fromNumNotifyPending = batteryNotifyPending = false;
    currentReadLen = preparedLen = lastToRadioLen = 0;
    logBackoff = false;
    {
        CriticalSection cs;
        shared.generation++;
        shared.linkUp = up;
        shared.readStarved = false;
        shared.events = 0;
        shared.toRadio.clear();
        shared.fromRadio.clear();
        shared.logs.clear();
    }
    linkIsUp = up;
    linkRssi = 0;
    updateAdvertising();
    wakeMain();
}

void linkDown(hci_con_handle_t handle)
{
    if (handle == HCI_CON_HANDLE_INVALID || handle != conHandle)
        return;
    conHandle = HCI_CON_HANDLE_INVALID;
    linkChanged(false);
}

void postEvent(uint32_t event, uint32_t passkey = 0, uint8_t status = 0)
{
    {
        CriticalSection cs;
        shared.events |= event;
        if (event & EV_PASSKEY)
            shared.passkey = passkey;
        if (event & EV_PAIR_FAILED)
            shared.pairingStatus = status;
    }
    wakeMain();
}

void sendPendingNotifications()
{
    if (conHandle == HCI_CON_HANDLE_INVALID)
        return;
    if (fromNumNotifyPending) {
        uint8_t value[4];
        little_endian_store_32(value, 0, fromNumValue);
        if (att_server_notify(conHandle, fromNumHandle, value, sizeof(value)) != ERROR_CODE_SUCCESS) {
            att_server_request_can_send_now_event(conHandle);
            return;
        }
        fromNumNotifyPending = false;
    }
    if (batteryNotifyPending) {
        if (att_server_notify(conHandle, batteryHandle, &batteryValue, 1) != ERROR_CODE_SUCCESS) {
            att_server_request_can_send_now_event(conHandle);
            return;
        }
        batteryNotifyPending = false;
    }
}

// Sent once BTstack says the controller has room, so a full buffer cannot lose it
void requestNotification(bool &pending, uint16_t cccd)
{
    if (conHandle == HCI_CON_HANDLE_INVALID || !(cccd & GATT_CLIENT_CHARACTERISTICS_CONFIGURATION_NOTIFICATION))
        return;
    pending = true;
    att_server_request_can_send_now_event(conHandle);
}

uint16_t readFromRadio(uint16_t offset, uint8_t *buffer, uint16_t bufferSize)
{
    // BTstack asks for the length, without a buffer, before it copies. At offset 0 that starts a new read: hand out the
    // next packet. Other offsets are Read Blobs for the rest of a packet longer than the MTU.
    if (offset == 0 && buffer == nullptr) {
        {
            CriticalSection cs;
            auto *slot = shared.fromRadio.front();
            if (slot) {
                memcpy(currentRead, slot->data, slot->len);
                currentReadLen = slot->len;
                shared.fromRadio.pop();
            } else {
                // The phone stops reading on an empty value; FromNum restarts it once there is more
                currentReadLen = 0;
                shared.readStarved = true;
            }
        }
        wakeMain();
        return currentReadLen;
    }
    return att_read_callback_handle_blob(currentRead, currentReadLen, offset, buffer, bufferSize);
}

uint16_t onAttRead(hci_con_handle_t con, uint16_t handle, uint16_t offset, uint8_t *buffer, uint16_t bufferSize)
{
    if (con != conHandle)
        return 0;
    if (handle == fromRadioHandle)
        return readFromRadio(offset, buffer, bufferSize);
    uint8_t value[4];
    if (handle == fromNumHandle) {
        little_endian_store_32(value, 0, fromNumValue);
        return att_read_callback_handle_blob(value, 4, offset, buffer, bufferSize);
    }
    if (handle == batteryHandle)
        return att_read_callback_handle_blob(&batteryValue, 1, offset, buffer, bufferSize);
    if (uint16_t *cccd = cccdFor(handle)) {
        little_endian_store_16(value, 0, *cccd);
        return att_read_callback_handle_blob(value, 2, offset, buffer, bufferSize);
    }
    return 0; // LogRadio only notifies
}

int enqueueToRadio(const uint8_t *data, uint16_t len)
{
    if (len == 0)
        return 0;
    if (len > MAX_TO_FROM_RADIO_SIZE)
        return ATT_ERROR_INVALID_ATTRIBUTE_VALUE_LENGTH;
    // Drop an exact repeat of the previous write, as the other BLE backends do
    if (len == lastToRadioLen && memcmp(lastToRadio, data, len) == 0)
        return 0;
    {
        CriticalSection cs;
        if (!shared.toRadio.push(shared.generation, data, len))
            return ATT_ERROR_INSUFFICIENT_RESOURCES;
    }
    memcpy(lastToRadio, data, len);
    lastToRadioLen = len;
    wakeMain();
    return 0;
}

// A ToRadio longer than the MTU arrives as Prepare Writes, then one Execute Write
int stageToRadio(uint16_t offset, const uint8_t *data, uint16_t len)
{
    if (offset > sizeof(prepared))
        return ATT_ERROR_INVALID_OFFSET;
    if (len > sizeof(prepared) - offset)
        return ATT_ERROR_INVALID_ATTRIBUTE_VALUE_LENGTH;
    memcpy(prepared + offset, data, len);
    preparedLen = std::max<uint16_t>(preparedLen, offset + len);
    return 0;
}

int finishLongWrite(uint16_t mode)
{
    if (mode == ATT_TRANSACTION_MODE_VALIDATE) {
        CriticalSection cs;
        return preparedLen && shared.toRadio.count == TO_RADIO_SLOTS ? ATT_ERROR_INSUFFICIENT_RESOURCES : 0;
    }
    if (mode == ATT_TRANSACTION_MODE_EXECUTE && preparedLen)
        enqueueToRadio(prepared, preparedLen);
    preparedLen = 0; // executed or cancelled
    return 0;
}

int onAttWrite(hci_con_handle_t con, uint16_t handle, uint16_t mode, uint16_t offset, uint8_t *buffer, uint16_t bufferSize)
{
    if (con != conHandle)
        return ATT_ERROR_UNLIKELY_ERROR;
    if (handle == 0) // validate, execute or cancel the queued long write
        return finishLongWrite(mode);
    if (handle == toRadioHandle)
        return mode == ATT_TRANSACTION_MODE_ACTIVE ? stageToRadio(offset, buffer, bufferSize) : enqueueToRadio(buffer, bufferSize);
    uint16_t *cccd = cccdFor(handle);
    if (!cccd || mode != ATT_TRANSACTION_MODE_NONE)
        return ATT_ERROR_WRITE_NOT_PERMITTED;
    if (bufferSize != 2)
        return ATT_ERROR_INVALID_ATTRIBUTE_VALUE_LENGTH;
    *cccd = little_endian_read_16(buffer, 0);
    return 0;
}

void onAttEvent(uint8_t packetType, uint16_t channel, uint8_t *packet, uint16_t size)
{
    (void)channel;
    (void)size;
    if (packetType != HCI_EVENT_PACKET)
        return;
    switch (hci_event_packet_get_type(packet)) {
    case ATT_EVENT_CONNECTED: {
        hci_con_handle_t handle = att_event_connected_get_handle(packet);
        if (conHandle == HCI_CON_HANDLE_INVALID) {
            conHandle = handle;
            linkChanged(true);
        } else if (handle != conHandle) {
            gap_disconnect(handle);
        }
        break;
    }
    case ATT_EVENT_DISCONNECTED:
        linkDown(att_event_disconnected_get_handle(packet));
        break;
    case ATT_EVENT_CAN_SEND_NOW:
        sendPendingNotifications();
        break;
    default:
        break;
    }
}

void onHciEvent(uint8_t packetType, uint16_t channel, uint8_t *packet, uint16_t size)
{
    (void)channel;
    (void)size;
    if (packetType != HCI_EVENT_PACKET)
        return;
    switch (hci_event_packet_get_type(packet)) {
    case BTSTACK_EVENT_STATE:
        if (btstack_event_state_get_state(packet) == HCI_STATE_WORKING) {
            bd_addr_t addr;
            gap_local_bd_addr(addr);
            CriticalSection cs;
            memcpy(shared.addr, addr, sizeof(shared.addr));
            shared.haveAddr = true;
        }
        break;
    case HCI_EVENT_DISCONNECTION_COMPLETE:
        linkDown(hci_event_disconnection_complete_get_connection_handle(packet));
        break;
    case GAP_EVENT_RSSI_MEASUREMENT:
        if (gap_event_rssi_measurement_get_con_handle(packet) == conHandle)
            linkRssi = (int8_t)gap_event_rssi_measurement_get_rssi(packet);
        break;
    default:
        break;
    }
}

void onSmEvent(uint8_t packetType, uint16_t channel, uint8_t *packet, uint16_t size)
{
    (void)channel;
    (void)size;
    if (packetType != HCI_EVENT_PACKET)
        return;
    switch (hci_event_packet_get_type(packet)) {
    // Only offered when the phone can neither show nor type a passkey, which a PIN mode cannot accept
    case SM_EVENT_JUST_WORKS_REQUEST:
        if (requirePasskey)
            sm_bonding_decline(sm_event_just_works_request_get_handle(packet));
        else
            sm_just_works_confirm(sm_event_just_works_request_get_handle(packet));
        break;
    case SM_EVENT_NUMERIC_COMPARISON_REQUEST:
        if (requirePasskey)
            sm_bonding_decline(sm_event_numeric_comparison_request_get_handle(packet));
        else
            sm_numeric_comparison_confirm(sm_event_numeric_comparison_request_get_handle(packet));
        break;
    case SM_EVENT_PASSKEY_DISPLAY_NUMBER:
        postEvent(EV_PASSKEY, sm_event_passkey_display_number_get_passkey(packet));
        break;
    case SM_EVENT_PASSKEY_DISPLAY_CANCEL:
        postEvent(EV_PASSKEY_CANCEL);
        break;
    case SM_EVENT_PAIRING_COMPLETE:
        if (sm_event_pairing_complete_get_status(packet) == ERROR_CODE_SUCCESS)
            postEvent(EV_PAIRED);
        else
            postEvent(EV_PAIR_FAILED, 0, sm_event_pairing_complete_get_status(packet));
        break;
    case SM_EVENT_REENCRYPTION_COMPLETE:
        // BTstack's report of a bonded phone pairing afresh (it forgot us); the pairing goes ahead. Drop the old bond, as
        // the ESP32 build does on a repeat pairing
        if (sm_event_reencryption_complete_get_status(packet) == ERROR_CODE_PIN_OR_KEY_MISSING) {
            bd_addr_t addr;
            sm_event_reencryption_complete_get_address(packet, addr);
            gap_delete_bonding((bd_addr_type_t)sm_event_reencryption_complete_get_addr_type(packet), addr);
        }
        break;
    default:
        break;
    }
}

int hexNibble(char c)
{
    if (c >= '0' && c <= '9')
        return c - '0';
    if (c >= 'a' && c <= 'f')
        return c - 'a' + 10;
    if (c >= 'A' && c <= 'F')
        return c - 'A' + 10;
    return -1;
}

// "6ba1b218-15a8-..." from BluetoothCommon.h to the 16 bytes in written order, as att_db_util takes them
bool parseUuid(const char *text, uint8_t uuid[16])
{
    size_t digits = 0;
    for (; *text; text++) {
        if (*text == '-')
            continue;
        int nibble = hexNibble(*text);
        if (nibble < 0 || digits == 32)
            return false;
        uuid[digits / 2] = digits % 2 ? (uuid[digits / 2] | nibble) : (nibble << 4);
        digits++;
    }
    return digits == 32;
}

struct SetupArgs {
    const char *name;
    bool requirePasskey;
    bool fixedPasskey;
    uint32_t passkey;
    bool advertise;
    bool ok;
    uint16_t dbSize;
};

void btSetup(void *arg)
{
    auto *args = static_cast<SetupArgs *>(arg);
    uint8_t service[16], toRadio[16], fromRadio[16], fromNum[16], logRadio[16];
    if (!parseUuid(MESH_SERVICE_UUID, service) || !parseUuid(TORADIO_UUID, toRadio) || !parseUuid(FROMRADIO_UUID, fromRadio) ||
        !parseUuid(FROMNUM_UUID, fromNum) || !parseUuid(LOGRADIO_UUID, logRadio))
        return;

    // In the PIN modes every Meshtastic attribute needs an authenticated (passkey) bond, so a first access makes the
    // phone pair. The CCCDs inherit the write permission, so subscribing needs it too.
    const uint8_t perm = args->requirePasskey ? ATT_SECURITY_AUTHENTICATED : ATT_SECURITY_NONE;
    const size_t nameLen = std::min(strlen(args->name), sizeof(scanData) - 2);
    uint8_t changedRange[4] = {0x01, 0x00, 0xff, 0xff};

    att_db_util_init();
    att_db_util_add_service_uuid16(ORG_BLUETOOTH_SERVICE_GENERIC_ACCESS);
    att_db_util_add_characteristic_uuid16(ORG_BLUETOOTH_CHARACTERISTIC_GAP_DEVICE_NAME, ATT_PROPERTY_READ, ATT_SECURITY_NONE,
                                          ATT_SECURITY_NONE, (uint8_t *)args->name, nameLen);
    att_db_util_add_service_uuid16(ORG_BLUETOOTH_SERVICE_GENERIC_ATTRIBUTE);
    serviceChangedHandle = att_db_util_add_characteristic_uuid16(ORG_BLUETOOTH_CHARACTERISTIC_GATT_SERVICE_CHANGED,
                                                                 ATT_PROPERTY_INDICATE, ATT_SECURITY_NONE, ATT_SECURITY_NONE,
                                                                 changedRange, sizeof(changedRange));
    att_db_util_add_service_uuid128(service);
    toRadioHandle =
        att_db_util_add_characteristic_uuid128(toRadio, ATT_PROPERTY_WRITE | ATT_PROPERTY_DYNAMIC, perm, perm, nullptr, 0);
    fromRadioHandle =
        att_db_util_add_characteristic_uuid128(fromRadio, ATT_PROPERTY_READ | ATT_PROPERTY_DYNAMIC, perm, perm, nullptr, 0);
    fromNumHandle = att_db_util_add_characteristic_uuid128(fromNum, ATT_PROPERTY_READ | ATT_PROPERTY_NOTIFY | ATT_PROPERTY_DYNAMIC,
                                                           perm, perm, nullptr, 0);
    logRadioHandle = att_db_util_add_characteristic_uuid128(
        logRadio, ATT_PROPERTY_READ | ATT_PROPERTY_NOTIFY | ATT_PROPERTY_DYNAMIC, perm, perm, nullptr, 0);
    att_db_util_add_service_uuid16(ORG_BLUETOOTH_SERVICE_BATTERY_SERVICE);
    batteryHandle = att_db_util_add_characteristic_uuid16(ORG_BLUETOOTH_CHARACTERISTIC_BATTERY_LEVEL,
                                                          ATT_PROPERTY_READ | ATT_PROPERTY_NOTIFY | ATT_PROPERTY_DYNAMIC,
                                                          ATT_SECURITY_NONE, ATT_SECURITY_NONE, nullptr, 0);
    args->dbSize = att_db_util_get_size();
    if (!serviceChangedHandle || !toRadioHandle || !fromRadioHandle || !fromNumHandle || !logRadioHandle || !batteryHandle)
        return; // the table did not fit BTstack's fixed-size buffer

    requirePasskey = args->requirePasskey;
    l2cap_init();
    sm_init();
    if (requirePasskey) {
        // We show the passkey (screen or log) and the phone types it in: an authenticated bond. BTstack drops the Secure
        // Connections bit when the framework's build lacks LE SC, leaving legacy passkey pairing.
        sm_set_io_capabilities(IO_CAPABILITY_DISPLAY_ONLY);
        sm_set_authentication_requirements(SM_AUTHREQ_BONDING | SM_AUTHREQ_MITM_PROTECTION | SM_AUTHREQ_SECURE_CONNECTION);
        if (args->fixedPasskey)
            sm_use_fixed_passkey_in_display_role(args->passkey);
    } else {
        sm_set_io_capabilities(IO_CAPABILITY_NO_INPUT_NO_OUTPUT);
        sm_set_authentication_requirements(SM_AUTHREQ_BONDING);
    }
    att_server_init(att_db_util_get_address(), onAttRead, onAttWrite);
    att_server_register_packet_handler(onAttEvent);
    hciRegistration.callback = &onHciEvent;
    hci_add_event_handler(&hciRegistration);
    smRegistration.callback = &onSmEvent;
    sm_add_event_handler(&smRegistration);

    // The apps scan for the service UUID, so it goes in the advertisement; the name goes in the scan response
    uint8_t *p = advData;
    *p++ = 2;
    *p++ = BLUETOOTH_DATA_TYPE_FLAGS;
    *p++ = 0x06; // LE General Discoverable, BR/EDR not supported
    *p++ = 17;
    *p++ = BLUETOOTH_DATA_TYPE_COMPLETE_LIST_OF_128_BIT_SERVICE_CLASS_UUIDS;
    reverse_128(service, p);
    p += 16;
    scanData[0] = nameLen + 1;
    scanData[1] = BLUETOOTH_DATA_TYPE_COMPLETE_LOCAL_NAME;
    memcpy(scanData + 2, args->name, nameLen);
    bd_addr_t noPeer = {};
    gap_advertisements_set_params(ADV_INTERVAL_MIN, ADV_INTERVAL_MAX, 0 /* connectable undirected */, 0, noPeer, 0x07, 0);
    gap_advertisements_set_data(p - advData, advData);
    gap_scan_response_set_data(nameLen + 2, scanData);
    advertisingWanted = args->advertise;
    updateAdvertising();
    hci_power_control(HCI_POWER_ON);
    args->ok = true;
}

void btSetAdvertising(void *arg)
{
    advertisingWanted = arg != nullptr;
    updateAdvertising();
}

void btDisconnect(void *)
{
    if (conHandle != HCI_CON_HANDLE_INVALID)
        gap_disconnect(conHandle);
}

void btNotifyFromNum(void *arg)
{
    fromNumValue = *static_cast<const uint32_t *>(arg);
    requestNotification(fromNumNotifyPending, fromNumCccd);
}

void btSetBattery(void *arg)
{
    batteryValue = *static_cast<const uint8_t *>(arg);
    requestNotification(batteryNotifyPending, batteryCccd);
}

void btConnParams(void *arg)
{
    auto *params = static_cast<const ConnParams *>(arg);
    if (conHandle != HCI_CON_HANDLE_INVALID)
        gap_request_connection_parameter_update(conHandle, params->minInterval, params->maxInterval, params->latency,
                                                params->timeout);
}

void btReadRssi(void *)
{
    if (conHandle != HCI_CON_HANDLE_INVALID)
        gap_read_rssi(conHandle);
}

struct LogArgs {
    const uint8_t *data;
    uint16_t len;
};

void btSendLog(void *arg)
{
    auto *line = static_cast<const LogArgs *>(arg);
    if (conHandle == HCI_CON_HANDLE_INVALID || !(logRadioCccd & GATT_CLIENT_CHARACTERISTICS_CONFIGURATION_NOTIFICATION))
        return;
    if (logBackoff && Throttle::isWithinTimespanMs(logBackoffStart, LOG_BACKOFF_MS))
        return;
    logBackoff = false;
    // BTstack does not cut a notification to the MTU, and a cut-off protobuf is no use to the phone: skip the line
    if (line->len + 3u > att_server_get_mtu(conHandle))
        return;
    if (att_server_notify(conHandle, logRadioHandle, line->data, line->len) != ERROR_CODE_SUCCESS) {
        logBackoff = true;
        logBackoffStart = millis();
    }
}

void btClearBonds(void *)
{
    for (int i = 0; i < le_device_db_max_count(); i++)
        le_device_db_remove(i);
}

// Main-loop side

class BluetoothPhoneAPI : public PhoneAPI, public concurrency::OSThread
{
  public:
    BluetoothPhoneAPI() : concurrency::OSThread("PicoWBluetooth") { api_type = TYPE_BLE; }

  protected:
    int32_t runOnce() override
    {
        if (setupFailed)
            return disable();
        workPending = false;
        if (!started && !startBtstack())
            return disable();
        applyRequests();
        serviceLink();
        // Phone to radio first: clients write want_config and read straight away, expecting the read to answer it
        drainToRadio();
        fillFromRadio();
        sendToPhone();
        if (workPending || notifyPending || toRadioWaiting())
            return 0;
        // The poll also covers a wakeup from the BTstack side that raced with this return value
        return linkUp ? 100 : 1000;
    }

    bool checkIsConnected() override { return linkIsUp; }

    // These run inside PhoneAPI's own processing, so they only take note; runOnce acts on it
    void onNowHasData(uint32_t fromRadioNum) override
    {
        fromNum = fromRadioNum;
        notifyPending = true;
        setIntervalFromNow(0);
    }
    void onConfigStart() override
    {
        LOG_INFO("BLE onConfigStart");
        connParams = &HIGH_THROUGHPUT;
    }
    void onConfigComplete() override
    {
        LOG_INFO("BLE onConfigComplete");
        connParams = &LOW_POWER;
    }

  private:
    bool started = false;
    bool setupFailed = false;
    bool advertisingApplied = false;
    bool deinitApplied = false;
    uint8_t batteryApplied = 0;
    bool batteryApplyPending = true;
    uint32_t handledGeneration = 0;
    bool linkUp = false;
    bool notifyPending = false;
    uint32_t fromNum = 0;
    const ConnParams *connParams = nullptr;
    bool passkeyShowing = false;
    uint32_t lastRssiPoll = 0;
    uint8_t scratch[MAX_TO_FROM_RADIO_SIZE];
    uint8_t logScratch[meshtastic_LogRecord_size];

    bool startBtstack()
    {
        started = true;
        const auto mode = config.bluetooth.mode;
        SetupArgs args = {};
        args.name = getDeviceName();
        args.requirePasskey = mode != meshtastic_Config_BluetoothConfig_PairingMode_NO_PIN;
        args.fixedPasskey = mode == meshtastic_Config_BluetoothConfig_PairingMode_FIXED_PIN;
        args.passkey = config.bluetooth.fixed_pin <= 999999 ? config.bluetooth.fixed_pin : defaultBLEPin;
        args.advertise = advertisingRequested && !deinitRequested;
        lwip_callback(btSetup, &args);
        if (!args.ok) {
            LOG_ERROR("BLE setup failed, GATT table %u bytes", args.dbSize);
            setupFailed = true;
            bleEnabled = false;
            return false;
        }
        advertisingApplied = args.advertise;
        LOG_INFO("BLE advertising as %s, %s pairing, GATT table %u bytes", args.name,
                 !args.requirePasskey ? "no PIN" : (args.fixedPasskey ? "fixed PIN" : "random PIN"), args.dbSize);
        return true;
    }

    void applyRequests()
    {
        const bool advertise = advertisingRequested && !deinitRequested;
        if (advertise != advertisingApplied) {
            advertisingApplied = advertise;
            lwip_callback(btSetAdvertising, advertise ? this : nullptr);
        }
        if (deinitRequested && !deinitApplied) {
            deinitApplied = true;
            lwip_callback(btDisconnect, nullptr);
        }
        if (batteryKnown && (batteryApplyPending || batteryRequested != batteryApplied)) {
            uint8_t level = batteryRequested;
            batteryApplied = level;
            batteryApplyPending = false;
            lwip_callback(btSetBattery, &level);
        }
    }

    void serviceLink()
    {
        uint32_t generation, events, passkey;
        uint8_t status;
        bool up;
        {
            CriticalSection cs;
            generation = shared.generation;
            up = shared.linkUp;
            events = shared.events;
            shared.events = 0;
            passkey = shared.passkey;
            status = shared.pairingStatus;
        }
        if (generation != handledGeneration) {
            handledGeneration = generation;
            linkUp = up;
            close(); // the session belonged to the previous link; a no-op when there was none
            notifyPending = false;
            connParams = nullptr;
            if (up) {
                LOG_INFO("BLE connected");
#ifdef MESHTASTIC_PHONEAPI_ACCESS_CONTROL
                setAdminAuthorized(false); // a new physical link starts unauthenticated
#endif
                publishStatus(meshtastic::BluetoothStatus::ConnectionState::CONNECTED);
            } else {
                LOG_INFO("BLE disconnected");
                publishStatus(meshtastic::BluetoothStatus::ConnectionState::DISCONNECTED);
                endPasskeyBanner();
            }
        }
        if (events & EV_PASSKEY)
            showPasskey(passkey);
        if (events & EV_PAIRED) {
            LOG_INFO("BLE pair success");
            publishStatus(meshtastic::BluetoothStatus::ConnectionState::CONNECTED);
        }
        if (events & EV_PAIR_FAILED) {
            LOG_INFO("BLE pair failed, status 0x%02x", status);
            publishStatus(meshtastic::BluetoothStatus::ConnectionState::DISCONNECTED);
        }
        if (events & (EV_PASSKEY_CANCEL | EV_PAIRED | EV_PAIR_FAILED))
            endPasskeyBanner();
    }

    void drainToRadio()
    {
        for (size_t i = 0; i < TO_RADIO_SLOTS; i++) {
            size_t len;
            {
                CriticalSection cs;
                auto *slot = shared.toRadio.front();
                // A write from a link this thread has not caught up with waits for the next pass
                if (!slot || slot->generation != handledGeneration)
                    return;
                len = slot->len;
                memcpy(scratch, slot->data, len);
                shared.toRadio.pop();
            }
            handleToRadio(scratch, len);
        }
    }

    bool toRadioWaiting()
    {
        CriticalSection cs;
        return shared.toRadio.front() != nullptr;
    }

    void fillFromRadio()
    {
        while (linkUp) {
            // Several packets ready while the config streams; after that one, so a dropped link loses at most that one
            const size_t depth = isSendingPackets() ? 1 : FROM_RADIO_SLOTS;
            {
                CriticalSection cs;
                if (shared.fromRadio.count >= depth)
                    return;
            }
            if (!available())
                return;
            const size_t len = getFromRadio(scratch);
            if (len == 0)
                return;
            CriticalSection cs;
            if (shared.generation != handledGeneration || !shared.fromRadio.push(handledGeneration, scratch, len))
                return; // the link went away meanwhile
        }
    }

    void sendToPhone()
    {
        if (!linkUp)
            return;
        bool restartReader;
        {
            CriticalSection cs;
            restartReader = shared.readStarved && shared.fromRadio.count > 0;
            if (restartReader)
                shared.readStarved = false;
        }
        // FromNum makes the phone read FromRadio: for new mesh data, or to resume a read loop that found the queue empty
        if (notifyPending || restartReader) {
            notifyPending = false;
            uint32_t value = fromNum;
            lwip_callback(btNotifyFromNum, &value);
        }
        if (connParams) {
            ConnParams params = *connParams;
            connParams = nullptr;
            lwip_callback(btConnParams, &params);
        }
        for (size_t i = 0; i < LOG_SLOTS; i++) {
            LogArgs line = {logScratch, 0};
            {
                CriticalSection cs;
                auto *slot = shared.logs.front();
                if (!slot)
                    break;
                line.len = slot->len;
                memcpy(logScratch, slot->data, slot->len);
                shared.logs.pop();
            }
            lwip_callback(btSendLog, &line);
        }
        if (Throttle::hasElapsed(lastRssiPoll, RSSI_POLL_MS)) {
            lastRssiPoll = millis();
            lwip_callback(btReadRssi, nullptr);
        }
    }

    void publishStatus(meshtastic::BluetoothStatus::ConnectionState connection)
    {
        meshtastic::BluetoothStatus newStatus(connection);
        bluetoothStatus->updateStatus(&newStatus);
    }

    void showPasskey(uint32_t passkey)
    {
        char key[8];
        snprintf(key, sizeof(key), "%06lu", (unsigned long)(passkey % 1000000));
        LOG_INFO("BLE pairing: enter passkey %s on the phone", key);
        powerFSM.trigger(EVENT_BLUETOOTH_PAIR);
        const std::string textkey(key);
        meshtastic::BluetoothStatus newStatus(textkey);
        bluetoothStatus->updateStatus(&newStatus);
#if HAS_SCREEN && !defined(MESHTASTIC_EXCLUDE_SCREEN)
        if (screen) {
            std::string message = "Bluetooth\nPIN\n[M]" + textkey.substr(0, 3) + " " + textkey.substr(3, 3);
            // pairing_pin lets the banner through on a locked device, as on nRF52
            graphics::BannerOverlayOptions opts;
            opts.message = message.c_str();
            opts.durationMs = 30000;
            opts.notificationType = graphics::notificationTypeEnum::pairing_pin;
            screen->showOverlayBanner(opts);
            passkeyShowing = true;
        }
#endif
    }

    void endPasskeyBanner()
    {
#if HAS_SCREEN && !defined(MESHTASTIC_EXCLUDE_SCREEN)
        if (passkeyShowing && screen)
            screen->endAlert();
#endif
        passkeyShowing = false;
    }
};

BluetoothPhoneAPI *phoneApi = nullptr;

void wakeMain()
{
    workPending = true;
    if (phoneApi)
        phoneApi->setIntervalFromNow(0);
    concurrency::mainDelay.interrupt();
}

} // namespace

void PicoWBluetooth::setup()
{
    if (phoneApi)
        return;
    LOG_INFO("Init Pico W Bluetooth");
    bleEnabled = true;
    phoneApi = new BluetoothPhoneAPI(); // its first run starts BTstack
}

void PicoWBluetooth::shutdown()
{
    advertisingRequested = false;
    wakeMain();
}

void PicoWBluetooth::resumeAdvertising()
{
    advertisingRequested = true;
    wakeMain();
}

void PicoWBluetooth::deinit()
{
    bleEnabled = false;
    deinitRequested = true;
    wakeMain();
}

void PicoWBluetooth::clearBonds()
{
    // Without the CYW43 (a plain Pico on this build) BTstack, and so its bond store, was never started
    if (rp2040.isPicoW())
        lwip_callback(btClearBonds, nullptr);
}

bool PicoWBluetooth::getAddress(uint8_t *addr)
{
    CriticalSection cs;
    if (!shared.haveAddr)
        return false;
    memcpy(addr, shared.addr, sizeof(shared.addr));
    return true;
}

bool PicoWBluetooth::isConnected()
{
    return linkIsUp;
}

int PicoWBluetooth::getRssi()
{
    return linkRssi;
}

bool PicoWBluetooth::isEnabled()
{
    return bleEnabled;
}

void PicoWBluetooth::sendLog(const uint8_t *logMessage, size_t length)
{
    // Queued for the main-loop thread: this runs inside the logger, which must not wait on the LWIP task
    if (!bleEnabled || !linkIsUp || length == 0 || xPortInIsrContext())
        return;
    {
        CriticalSection cs;
        if (!shared.logs.push(shared.generation, logMessage, length))
            return; // full or too long: drop the line
    }
    wakeMain();
}

void PicoWBluetooth::setBatteryLevel(uint8_t level)
{
    if (batteryKnown && batteryRequested == level)
        return;
    batteryRequested = level;
    batteryKnown = true;
    wakeMain();
}

#endif
