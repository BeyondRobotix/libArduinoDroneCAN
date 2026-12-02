#ifndef ARDU_DRONECAN
#define ARDU_DRONECAN

#include <dronecan_msgs.h>
#include <Arduino.h>
#ifdef CANL431
    #include <canL431.h>
#endif
#ifdef CANH7
    #include <canH743.h>
#endif
#ifdef ARDUINO_NUCLEO_H723ZG
    #include <canH723.h>
#endif
#include <storage.h>
#include <vector>
#include <IWatchdog.h>
#include <app.h>
#include <simple_dronecanmessages.h>

#if defined(CANL431) && defined(CANARD_ENABLE_CANFD) && CANARD_ENABLE_CANFD
    #error "CANFD requested on L431; bxCAN hardware does not support FDCAN. Use a CoreNode/MicroNodePlus build, or drop -DCANARD_ENABLE_CANFD."
#endif

/*
    Build-time trims for images with a tight flash budget, such as
    BR_bootloader, which must fit in 36 KB on the L431. Define them in
    build_flags. Apps normally define neither.

    DRONECAN_NO_PARAMETER_STORAGE
        Parameters live in RAM only: nothing is loaded from or written to
        flash, and the SAVE / ERASE opcodes succeed without writing. Drops
        the log-structured storage layer (about 2 KB).
    DRONECAN_NO_IMAGE_CRC
        GetNodeInfo reports an image CRC only if the app sets image_crc
        itself; the running image is not hashed at init.
*/

#define MIN(a, b) ((a) < (b) ? (a) : (b))
#define C_TO_KELVIN(temp) (temp + 273.15f)
#define ARRAY_SIZE(x) (sizeof(x) / sizeof(x[0]))
#define APP_BOOTLOADER_COMMS_MAGIC 0xc544ad9a
#define PREFERRED_NODE_ID 100

class DroneCAN
{
private:
#if CANARD_ENABLE_CANFD
    // CANARD_MEM_BLOCK_SIZE is 128 B when CANFD is enabled (vs 32 B for classic),
    // so we scale the pool to keep block headroom for ~64 in-flight transfers.
    uint8_t memory_pool[8192];
#else
    uint8_t memory_pool[1024];
#endif
    struct uavcan_protocol_NodeStatus node_status;
    CanardCANFrame CAN_TX_msg;
    CanardCANFrame CAN_rx_msg;
    CanardCANFrame rx_frame;
    uint32_t looptime;
    bool led_state = false;
    uint64_t uptime = 0;
    std::vector<size_t> sorted_indices;                   // built on first use
    int node_id = 0;
    char node_name[80];

    struct firmware_update
    {
        char path[256];
        uint8_t node_id;
        uint8_t transfer_id;
        uint32_t last_read_ms;
        int fd;
        uint32_t offset;
        uint8_t read_tid;     // transfer ID of the read in flight
        bool read_in_flight;
    } fwupdate;

    // Transfer IDs of reads given up on, kept out of use for a while so a
    // late reply can't match a later read (see send_firmware_read()). Outside
    // fwupdate because they must survive begin_firmware_download().
    static constexpr uint32_t FW_TID_QUARANTINE_MS = 10000;
    uint32_t fw_tid_quarantined_ = 0;
    uint32_t fw_tid_abandoned_ms_[32] = {};
    void abandon_firmware_read();

    struct dynamic_node_allocation
    {
        uint32_t send_next_node_id_allocation_request_at_ms;
        uint32_t node_id_allocation_unique_id_offset;
    } DNA;

    struct app_bootloader_comms
    {
        uint32_t magic;
        uint32_t ip;
        uint32_t netmask;
        uint32_t gateway;
        uint32_t reserved;
        uint8_t server_node_id;
        uint8_t my_node_id;
        uint8_t path[201];
    };

    static void getUniqueID(uint8_t id[16]);
    uint8_t get_preferred_node_id();

    void read_parameter_memory();

    // Signature over the parameter name list, stored with the values so a
    // firmware update that changes the layout invalidates stale contents.
    uint32_t parameter_signature() const;

    /*
        Which slot this node's parameters occupy in the shared storage log.
        All instances on a board share one pair of flash pages and are told
        apart by this tag, so a dual-CAN node costs no extra flash. PORT1 and
        PORT2 map to instances 0 and 1; BOTH is a single bridged node, so it
        shares instance 0 with the plain single-port case.
    */
    uint8_t storage_instance() const
    {
        return (port_ == CanPort::PORT2) ? 1 : 0;
    }

    // Note that a parameter changed and needs persisting. The actual write
    // is deferred so a burst of GetSet writes collapses into one flush.
    void mark_parameters_dirty();

    // Called from cycle(): writes pending parameter changes once the write
    // burst has gone quiet. No-op when nothing is dirty.
    void service_parameter_persist();

    void request_DNA();
    void send_NodeStatus(void);
    void process1HzTasks(uint64_t timestamp_usec);
    void processTx();
    void processRx();
    static uint64_t micros64();

    // Helper function to set parameter by index with validation and persistence
    void setParameterByIndex(size_t idx, float value);

    // Helper function to find parameter index by name
    size_t getParameterIndex(const char *name, size_t name_len);

public:
    /*
        True if this boot followed an independent-watchdog reset. The app
        init()s clear the MCU's reset flags (see take_reset_cause() in
        dronecan.cpp), so use this rather than IWatchdog.isReset() after init().
    */
    static bool watchdog_reset();

    struct parameter
    {
        const char *name;
        enum uavcan_protocol_param_Value_type_t type;
        float value;
        float min_value;
        float max_value;
    };

    // Shorter type aliases for parameter definitions
    static constexpr uavcan_protocol_param_Value_type_t INT = UAVCAN_PROTOCOL_PARAM_VALUE_INTEGER_VALUE;
    static constexpr uavcan_protocol_param_Value_type_t REAL = UAVCAN_PROTOCOL_PARAM_VALUE_REAL_VALUE;
    static constexpr uavcan_protocol_param_Value_type_t FLOAT = UAVCAN_PROTOCOL_PARAM_VALUE_REAL_VALUE;
    static constexpr uavcan_protocol_param_Value_type_t BOOL = UAVCAN_PROTOCOL_PARAM_VALUE_BOOLEAN_VALUE;
    static constexpr uavcan_protocol_param_Value_type_t STRING = UAVCAN_PROTOCOL_PARAM_VALUE_STRING_VALUE;

    /*
        Selects the wire format on H7 boards. Classic = CAN 2.0B (8-byte payload);
        FDnX = CANFD (up to 64 bytes) with the data phase at n x the 1 Mbps
        arbitration bitrate — pick the variant matching the autopilot's
        CAN_Px_FDBITRATE (4 -> FD4X, 8 -> FD8X). FD is a back-compat alias for
        FD4X. FD modes require a board JSON that defines
        -DCANARD_ENABLE_CANFD=1 (CoreNode / MicroNodePlus); on L431 the #error
        above blocks the FD build entirely.

        Enumerator values encode the data-phase multiplier — keep them in sync
        with ACANFD's DataBitRateFactor (x1..x10).
    */
    enum class CanMode : uint8_t {
        Classic = 0,
        FD2X    = 2,
        FD4X    = 4,
        FD8X    = 8,
        FD      = FD4X,
    };

    /*
        Selects which physical CAN port this instance runs on (H7 only).
        PORT1 = board's primary/existing port (preserves current pin/peripheral).
        PORT2 = secondary port (placeholder pins — confirm from board schematic).
        BOTH  = bridged: TX fans out to both ports, RX merged into one canard
                instance (libcanard's transfer-ID dedup handles duplicates).
        L4 (MicroNode) always uses its single port regardless of this value.
    */
    enum class CanPort : uint8_t {
        PORT1 = 0,  // CoreNode -> FDCAN2 (PB_5/PB_6); MicroNodePlus -> FDCAN1 (PD_0/PD_1)
        PORT2 = 1,  // Placeholder pins — verify with board schematic before use
        BOTH  = 2,  // Bridged redundant-interface mode
    };

    std::vector<parameter> parameters;

    // copy a parameter list into the object
    void set_parameters(const std::vector<parameter> &param_list)
    {
        parameters = param_list;
    }

    /*
        persist_on_set (default true) makes a parameter written over CAN
        (uavcan.protocol.param.GetSet) persist by itself, matching AP_Periph's
        set_and_save_ifchanged() behaviour -- which is what users coming from
        ArduPilot expect from Mission Planner's parameter write.

        Writes are coalesced, not immediate: a set marks the parameter set
        dirty and cycle() flushes once PARAM_PERSIST_DELAY_MS has passed with
        no further writes. A GCS burst of N parameters therefore costs one
        flush, not N. Unchanged values are skipped entirely.

        Set false for the strict DroneCAN behaviour, where GetSet writes are
        RAM-only and ExecuteOpcode(SAVE) is the only thing that persists.
        ExecuteOpcode(SAVE) works either way.
    */
    void init(CanardOnTransferReception onTransferReceived,
              CanardShouldAcceptTransfer shouldAcceptTransfer,
              const std::vector<parameter> &param_list,
              const char *name,
              CanMode mode = CanMode::Classic,
              CanPort port = CanPort::PORT1,
              int storage_page = -1,
              bool persist_on_set = true);
    void init(const std::vector<parameter> &param_list,
              const char *name,
              CanMode mode = CanMode::Classic,
              CanPort port = CanPort::PORT1,
              int storage_page = -1,
              bool persist_on_set = true);

    /*
        Bare init: brings up CAN + canard without touching parameter storage.
        Used by environments that don't have writable parameter flash (e.g. bootloader)
        or that want to avoid the std::vector parameter machinery entirely.

        preferred_node_id != 0  -> set as local node ID, skip DNA on first cycle()
        preferred_node_id == 0  -> DNA runs during cycle() as usual
    */
    void init(CanardOnTransferReception onTransferReceived,
              CanardShouldAcceptTransfer shouldAcceptTransfer,
              const char *name,
              uint8_t preferred_node_id,
              CanMode mode = CanMode::Classic,
              CanPort port = CanPort::PORT1);

    /*
        Returns the default per-frame canfd flag for this node, as set by init(mode).
        Used by user broadcast helpers (e.g. sendUavcanMsg) so a node init'd with
        CanMode::FD defaults its broadcasts to FD without callers passing a flag.
    */
    bool canfd_default() const { return canfd_default_; }

    /*
        False if a parameter flash write or erase has failed since the last
        successful load. Callers can fold this into NodeStatus health via
        set_node_status_override().
    */
    bool storage_healthy() const { return DroneCAN_Storage::healthy(); }

    /*
        Write any pending parameter changes to flash now, bypassing the
        coalescing delay. Called automatically before a RestartNode reset and
        by ExecuteOpcode(SAVE); call it directly before any other deliberate
        power-down or reset. Returns false if the write failed; returns true
        when there was nothing to do.
    */
    bool flush_parameters();

    /* True if a parameter change is waiting to be written to flash. */
    bool parameters_dirty() const { return params_dirty_; }

    /*
        Optional hook: called from handle_file_read_response() with each chunk
        of firmware data before fwupdate.offset is advanced. If unset, the
        chunk is discarded (current upstream behavior). Set by the bootloader
        to persist chunks to flash.
    */
    typedef void (*firmware_write_fn)(uint32_t offset, const uint8_t *data, uint16_t len);
    void set_firmware_write_callback(firmware_write_fn cb) { firmware_write_cb = cb; }

private:
    firmware_write_fn firmware_write_cb = nullptr;
    void compute_image_crc();

public:

    CanardInstance canard;
    int version_major = 0;
    int version_minor = 0;
    uint32_t vcs_commit = 0;
    // CRC-64-WE of the running image, computed in init() unless set first.
    uint64_t image_crc = 0;
    int hardware_version_major = 0;
    int hardware_version_minor = 0;

    // used in callbacks
    void handle_GetNodeInfo(CanardRxTransfer *transfer);
    void handle_param_GetSet(CanardRxTransfer *transfer);
    void handle_param_ExecuteOpcode(CanardRxTransfer *transfer);
    void handle_RestartNode(CanardRxTransfer *transfer);
    void handle_begin_firmware_update(CanardRxTransfer *transfer);
    void handle_file_read_response(CanardRxTransfer *transfer);
    int handle_DNA_Allocation(CanardRxTransfer *transfer);

    /*
        Drive the firmware-update FileRead client. Caller (bootloader) sets
        fwupdate.{node_id,path,offset} via begin_firmware_download(), then
        calls this in its main loop; it self-rate-limits to 750 ms between
        requests.
    */
    void send_firmware_read();

    /*
        Bootloader-side entry point: arm the FileRead client for an image
        held by `server_node_id` at `remote_path`. Idempotent.
    */
    void begin_firmware_download(uint8_t server_node_id, const char *remote_path);

    /* Inspect current download state. */
    bool firmware_download_active() const { return fwupdate.node_id != 0; }
    uint32_t firmware_download_offset() const { return fwupdate.offset; }
    void firmware_download_finish();

    /*
        Override the health / mode / VSSC reported by send_NodeStatus().
        When `override_active` is true, send_NodeStatus uses these values
        instead of its defaults and instead of the firmware-update path.
        Set by callers that need to publish a non-default state (bootloader
        flagging a flash failure, app reporting degraded sensors, etc.).
    */
    void set_node_status_override(uint8_t health, uint8_t mode, uint16_t vssc)
    {
        node_status_override_health = health;
        node_status_override_mode   = mode;
        node_status_override_vssc   = vssc;
        node_status_override_active = true;
    }
    void clear_node_status_override() { node_status_override_active = false; }

    /*
        Pin toggled at 1 Hz inside cycle() as an "alive" heartbeat. Defaults to
        the variant's LED_BUILTIN (MicroNode: 19/PB3, MicroNodePlus: PB0);
        disabled on boards whose variant names no LED. Set to -1 to disable --
        needed by callers that want to drive the LED with their own state
        machine (e.g. bootloader update progress / error patterns).
    */
    void set_cycle_led_pin(int pin)
    {
        cycle_led_pin = pin;
        if (pin >= 0) {
            pinMode(pin, OUTPUT);
        }
    }

private:
    bool     node_status_override_active = false;
    uint8_t  node_status_override_health = 0;
    uint8_t  node_status_override_mode   = 0;
    uint16_t node_status_override_vssc   = 0;
#if defined(LED_BUILTIN) && (LED_BUILTIN != PNUM_NOT_DEFINED)
    int      cycle_led_pin = LED_BUILTIN;
#else
    int      cycle_led_pin = -1;
#endif
    bool     canfd_default_ = false;
    CanPort  port_          = CanPort::PORT1;
    uint32_t storage_page_  = 0; // resolved by init() from the storage_page arg

    /*
        Tell BR_bootloader this firmware is good once it has run for
        FIRMWARE_OK_AFTER_MS, as AP_Periph does with RTC_BOOT_FWOK (here in
        BOOTCOM's spare word at 0xF0). After a watchdog reset the bootloader then boots
        the app straight back up, instead of holding the node in the
        bootloader (a node that resets in flight should come back). A new
        image that crashes before then is held, so it can be replaced over
        CAN. Only the app init()s arm this; the bootloader's bare init()
        must never mark itself as good.
    */
    static constexpr uint32_t FIRMWARE_OK_AFTER_MS = 30000;
    bool     mark_firmware_ok_ = false;
    bool     firmware_ok_marked_ = false;
    void mark_firmware_ok();

    // Deferred parameter persistence (see the persist_on_set note on init())
    bool     persist_on_set_ = true;
    bool     params_dirty_   = false;
    uint32_t params_dirty_ms_ = 0;

    /*
        Quiet period after the last parameter write before the flush runs.
        Long enough to swallow a GCS "write all parameters" burst into a
        single flash write, short enough that a user changing a value and
        pulling power still gets it saved.
    */
    static constexpr uint32_t PARAM_PERSIST_DELAY_MS = 500;

public:

    // user methods
    void cycle();
    void debug(const char *msg, uint8_t level);
    float getParameter(const char *name);
    int setParameter(const char *name, float value);
};

void DroneCANonTransferReceived(DroneCAN &dronecan, CanardInstance *ins, CanardRxTransfer *transfer);
bool DroneCANshouldAcceptTransfer(const CanardInstance *ins,
                                  uint64_t *out_data_type_signature,
                                  uint16_t data_type_id,
                                  CanardTransferType transfer_type,
                                  uint8_t source_node_id);

// Definition of the DroneCAN&-taking sendUavcanMsg overload declared in
// simple_dronecanmessages.h. Has to live here so DroneCAN's member functions
// are complete at template instantiation time.
template<typename Msg>
inline void sendUavcanMsg(DroneCAN      &dronecan,
                          Msg           &pkt,
                          uint8_t        priority)
{
    sendUavcanMsg(dronecan.canard, pkt, priority, dronecan.canfd_default());
}

#endif // ARDU_DRONECAN