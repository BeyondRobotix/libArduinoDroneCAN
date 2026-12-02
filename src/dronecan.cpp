#include <dronecan.h>

// Bring up the board-specific CAN peripheral(s) for the requested mode and port.
// L431 is single-port; port arg is ignored and the fixed remap=2 (PB8/PB9) is used.
static bool dronecan_can_init(DroneCAN::CanMode mode, uint8_t port)
{
#ifdef CANL431
    (void)port; // L431 has one fixed CAN port wired at remap=2 (PB8/PB9)
#if CANARD_ENABLE_CANFD
    if (mode != DroneCAN::CanMode::Classic) return CANInit_fd(CAN_1000KBPS, 2);
#else
    (void)mode;
#endif
    return CANInit(CAN_1000KBPS, 2);
#else
#if CANARD_ENABLE_CANFD
    // CanMode enumerator values encode the data-phase bitrate multiplier.
    if (mode != DroneCAN::CanMode::Classic) {
        return CANInit_fd(CAN_1000KBPS, port, (uint8_t)mode);
    }
#else
    (void)mode;
#endif
    return CANInit(CAN_1000KBPS, port);
#endif
}

#ifndef DRONECAN_NO_IMAGE_CRC
// Image extent from the STM32 startup code and linker scripts. It matches the
// .bin byte for byte, so a host can check image_crc against the file.
extern "C" const uint8_t g_pfnVectors[];
extern "C" const uint8_t _sidata[];
extern "C" uint8_t _sdata[];
extern "C" uint8_t _edata[];

// CRC-64-WE, as the SoftwareVersion DSDL suggests: poly 0x42F0E1EBA9EA3693,
// init and xorout all ones. One nibble per step keeps the table to 128 bytes.
static const uint64_t crc64_we_nibble[16] = {
    0x0000000000000000ULL, 0x42F0E1EBA9EA3693ULL,
    0x85E1C3D753D46D26ULL, 0xC711223CFA3E5BB5ULL,
    0x493366450E42ECDFULL, 0x0BC387AEA7A8DA4CULL,
    0xCCD2A5925D9681F9ULL, 0x8E224479F47CB76AULL,
    0x9266CC8A1C85D9BEULL, 0xD0962D61B56FEF2DULL,
    0x17870F5D4F51B498ULL, 0x5577EEB6E6BB820BULL,
    0xDB55AACF12C73561ULL, 0x99A54B24BB2D03F2ULL,
    0x5EB4691841135847ULL, 0x1C4488F3E8F96ED4ULL,
};
#endif

/*
    Read and clear the MCU's reset-cause flags, once per boot. BR_bootloader
    leaves them set for the app, and holds an app that a watchdog reset before
    it had marked itself OK (mark_firmware_ok()). Left set, they make the next
    ordinary reset (RestartNode, NRST) look like that early crash, and a good
    firmware is held in the bootloader. AP_Periph clears them at HAL init.
    Only the app init()s call this; watchdog_reset() keeps the answer for
    sketches, which can no longer get it from IWatchdog.isReset().
*/
static bool watchdog_reset_ = false;

static void take_reset_cause()
{
    static bool taken = false;
    if (taken)
    {
        return;
    }
    taken = true;
#if defined(STM32H7xx) || defined(STM32H7)
    watchdog_reset_ = (RCC->RSR & RCC_RSR_IWDG1RSTF) != 0;
    RCC->RSR |= RCC_RSR_RMVF;
#else
    watchdog_reset_ = (RCC->CSR & RCC_CSR_IWDGRSTF) != 0;
    RCC->CSR |= RCC_CSR_RMVF;
#endif
}

bool DroneCAN::watchdog_reset()
{
    return watchdog_reset_;
}

void DroneCAN::compute_image_crc()
{
#ifdef DRONECAN_NO_IMAGE_CRC
    return; // trimmed out; reported only if the app sets image_crc
#else
    if (this->image_crc != 0)
    {
        return; // set by the app
    }
    const uint8_t *p = g_pfnVectors;
    const uint8_t *end = _sidata + (_edata - _sdata);
    uint64_t crc = ~0ULL;
    while (p < end)
    {
        crc ^= (uint64_t)*p++ << 56;
        crc = (crc << 4) ^ crc64_we_nibble[crc >> 60];
        crc = (crc << 4) ^ crc64_we_nibble[crc >> 60];
        if (((uintptr_t)p & 0xFFF) == 0)
        {
            IWatchdog.reload();
        }
    }
    this->image_crc = ~crc;
#endif
}

/*
    Kick off the CAN driver, Canard, do some parameter management
*/
void DroneCAN::init(CanardOnTransferReception onTransferReceived,
                    CanardShouldAcceptTransfer shouldAcceptTransfer,
                    const std::vector<parameter> &param_list,
                    const char *name,
                    CanMode mode,
                    CanPort port,
                    int storage_page,
                    bool persist_on_set)
{
    port_         = port;
    storage_page_ = (storage_page >= 0)
                  ? (uint32_t)storage_page
                  : DroneCAN_Storage::default_page();
    canfd_default_ = (mode != CanMode::Classic);
    persist_on_set_ = persist_on_set;
    mark_firmware_ok_ = true;
    take_reset_cause();
    dronecan_can_init(mode, (uint8_t)port);

    strncpy(this->node_name, name, sizeof(this->node_name));

    IWatchdog.reload();

    compute_image_crc();

    canardInit(&canard,
               memory_pool,
               sizeof(memory_pool),
               onTransferReceived,
               shouldAcceptTransfer,
               NULL);

    // initialise the internal LED (configurable via set_cycle_led_pin)
    if (cycle_led_pin >= 0) {
        pinMode(cycle_led_pin, OUTPUT);
    }

    IWatchdog.reload();

    // put our user params into memory
    this->set_parameters(param_list);

    // get the parameters from flash storage
    this->read_parameter_memory();

    // use the stored NODEID parameter to set the local node ID directly
    uint8_t preferred = this->get_preferred_node_id();
    if (preferred > 0 && preferred <= 127)
    {
        canardSetLocalNodeID(&this->canard, preferred);
        if (Serial) {
            Serial.print("Using stored node ID: ");
            Serial.println(preferred);
        }
    }
    else
    {
        if (Serial) Serial.println("No valid node ID, DNA will run during cycle()");
    }
}

// Adapter functions that match libcanard callback signatures and forward
// to the library-provided helpers using the CanardInstance user_reference.
static void DroneCAN_on_reception_adapter(CanardInstance* ins, CanardRxTransfer* transfer)
{
    DroneCAN* self = (DroneCAN*)canardGetUserReference(ins);
    if (self)
    {
        DroneCANonTransferReceived(*self, ins, transfer);
    }
}

static bool DroneCAN_should_accept_adapter(const CanardInstance* ins,
                                           uint64_t* out_data_type_signature,
                                           uint16_t data_type_id,
                                           CanardTransferType transfer_type,
                                           uint8_t source_node_id)
{
    // Use the existing helper as the default behaviour
    return DroneCANshouldAcceptTransfer(ins, out_data_type_signature, data_type_id, transfer_type, source_node_id);
}

// Convenience init: uses the built-in adapters and stores `this` as the
// CanardInstance user reference so the adapters can forward to the proper
// DroneCAN instance.
void DroneCAN::init(const std::vector<parameter> &param_list,
                    const char *name,
                    CanMode mode,
                    CanPort port,
                    int storage_page,
                    bool persist_on_set)
{
    port_         = port;
    storage_page_ = (storage_page >= 0)
                  ? (uint32_t)storage_page
                  : DroneCAN_Storage::default_page();
    canfd_default_ = (mode != CanMode::Classic);
    persist_on_set_ = persist_on_set;
    mark_firmware_ok_ = true;
    take_reset_cause();
    dronecan_can_init(mode, (uint8_t)port);

    strncpy(this->node_name, name, sizeof(this->node_name));

    IWatchdog.reload();

    compute_image_crc();

    canardInit(&canard,
               memory_pool,
               sizeof(memory_pool),
               DroneCAN_on_reception_adapter,
               DroneCAN_should_accept_adapter,
               this);

    // initialise the internal LED (configurable via set_cycle_led_pin)
    if (cycle_led_pin >= 0) {
        pinMode(cycle_led_pin, OUTPUT);
    }

    IWatchdog.reload();

    // put our user params into memory
    this->set_parameters(param_list);

    // get the parameters from flash storage
    this->read_parameter_memory();

    // use the stored NODEID parameter to set the local node ID directly
    uint8_t preferred = this->get_preferred_node_id();
    if (preferred > 0 && preferred <= 127)
    {
        canardSetLocalNodeID(&this->canard, preferred);
        if (Serial) {
            Serial.print("Using stored node ID: ");
            Serial.println(preferred);
        }
    }
    else
    {
        if (Serial) Serial.println("No valid node ID, DNA will run during cycle()");
    }
}

/*
    Bare init: CAN + canard only. No parameter storage, no std::vector.
    preferred_node_id seeds canardSetLocalNodeID directly; 0 leaves DNA to cycle().
*/
void DroneCAN::init(CanardOnTransferReception onTransferReceived,
                    CanardShouldAcceptTransfer shouldAcceptTransfer,
                    const char *name,
                    uint8_t preferred_node_id,
                    CanMode mode,
                    CanPort port)
{
    port_          = port;
    storage_page_  = DroneCAN_Storage::default_page();
    canfd_default_ = (mode != CanMode::Classic);
    dronecan_can_init(mode, (uint8_t)port);

    strncpy(this->node_name, name, sizeof(this->node_name));

    IWatchdog.reload();

    compute_image_crc();

    canardInit(&canard,
               memory_pool,
               sizeof(memory_pool),
               onTransferReceived,
               shouldAcceptTransfer,
               this);

    IWatchdog.reload();

    if (preferred_node_id > 0 && preferred_node_id <= 127)
    {
        canardSetLocalNodeID(&this->canard, preferred_node_id);
    }
}

/*
    Gets the node id our DNA requests on init
*/
uint8_t DroneCAN::get_preferred_node_id()
{
    float ret = this->getParameter("NODEID");
    if (ret >= 0 && ret <= 127)
    {
        return (uint8_t)ret;
    }
    /* NODEID isn't in the parameter table -- try to add it, then fall back
       to the compile-time default. setParameter() returns -1 silently if the
       parameter doesn't already exist (it only updates, never inserts), so
       recursing here -- as the original code did -- would loop forever and
       blow the stack. Just return the default and let the caller decide what
       to do with it. */
    if (Serial) Serial.println("No NODEID in storage, using default");
    this->setParameter("NODEID", PREFERRED_NODE_ID);
    return PREFERRED_NODE_ID;
}

/*
    Processes any DroneCAN actions required. Call as quickly as practical !
*/
void DroneCAN::cycle()
{
    const uint32_t now = millis();

    if (now - this->looptime > 1000)
    {
        this->looptime = millis();
        this->process1HzTasks(this->micros64());
        if (mark_firmware_ok_ && !firmware_ok_marked_ && now > FIRMWARE_OK_AFTER_MS)
        {
            mark_firmware_ok();
        }
        if (cycle_led_pin >= 0)
        {
            digitalWrite(cycle_led_pin, this->led_state);
            this->led_state = !this->led_state;
        }
    }

    this->processRx();
    this->processTx();

    // Write out any coalesced parameter changes once the burst has settled
    this->service_parameter_persist();
}

/*
    Write ArduPilot's RTC_BOOT_FWOK value into BOOTCOM's spare word at 0xF0,
    which BR_bootloader reads (and clears) on every boot. AP_Periph uses RTC
    backup register 0 for this; RAM is kept across a watchdog reset, needs no
    backup-domain set-up, and the region is reserved in every app's linker
    script. A full, aligned 64-bit write, then commit_bootcom_writes() for the
    H7's ECC.
*/
static void commit_bootcom_writes();

void DroneCAN::mark_firmware_ok()
{
    static constexpr uint64_t RTC_BOOT_FWOK = 0xb0093a26u;
    *(volatile uint64_t *)(0x20000000u + 0xF0u) = RTC_BOOT_FWOK;
    commit_bootcom_writes();
    firmware_ok_marked_ = true;
}

/*
    Note that a parameter changed and needs writing to flash. The write is
    deferred: each call restarts the quiet timer, so a GCS writing N
    parameters back-to-back produces a single flash write rather than N.
*/
void DroneCAN::mark_parameters_dirty()
{
    params_dirty_    = true;
    params_dirty_ms_ = millis();
}

/*
    Write pending parameter changes now, ignoring the coalescing delay.
    Returns true if there was nothing to do or the write succeeded.
*/
bool DroneCAN::flush_parameters()
{
#ifdef DRONECAN_NO_PARAMETER_STORAGE
    params_dirty_ = false; // RAM-only parameters: nothing to write
    return true;
#else
    if (!params_dirty_)
    {
        return true;
    }

    std::vector<float> values(parameters.size());
    for (size_t i = 0; i < parameters.size(); i++)
    {
        values[i] = parameters[i].value;
    }

    const bool ok = DroneCAN_Storage::save_all(values.data(), values.size(), storage_page_,
                                               storage_instance(), parameter_signature());
    if (ok)
    {
        params_dirty_ = false;
    }
    else if (Serial)
    {
        Serial.println("Storage: parameter flush failed");
    }
    return ok;
#endif
}

/*
    Called every cycle(). Flushes once PARAM_PERSIST_DELAY_MS has elapsed
    with no further parameter writes.
*/
void DroneCAN::service_parameter_persist()
{
    if (!params_dirty_)
    {
        return;
    }
    if (millis() - params_dirty_ms_ < PARAM_PERSIST_DELAY_MS)
    {
        return;
    }
    // On failure, clear the dirty flag anyway -- flush_parameters() has
    // already reported it and latched storage_healthy() false. Retrying
    // every cycle would just stall the node on a dead flash sector.
    if (!flush_parameters())
    {
        params_dirty_ = false;
    }
}

/*
    For compatibility
*/
uint64_t DroneCAN::micros64()
{
    return (uint64_t)micros();
}

/*
    Returns the unique STM CPU ID required for DNA
*/
void DroneCAN::getUniqueID(uint8_t uniqueId[16])
{
    memset(uniqueId, 0, 16);

    uint32_t cpuid0 = HAL_GetUIDw0();
    uint32_t cpuid1 = HAL_GetUIDw1();
    uint32_t cpuid2 = HAL_GetUIDw2();

    uniqueId[0] = (uint8_t)(cpuid0 >> 24);
    uniqueId[1] = (uint8_t)(cpuid0 >> 16);
    uniqueId[2] = (uint8_t)(cpuid0 >> 8);
    uniqueId[3] = (uint8_t)(cpuid0);
    uniqueId[4] = (uint8_t)(cpuid1 >> 24);
    uniqueId[5] = (uint8_t)(cpuid1 >> 16);
    uniqueId[6] = (uint8_t)(cpuid1 >> 8);
    uniqueId[7] = (uint8_t)(cpuid1);
    uniqueId[8] = (uint8_t)(cpuid2 >> 24);
    uniqueId[9] = (uint8_t)(cpuid2 >> 16);
    uniqueId[10] = (uint8_t)(cpuid2 >> 8);
    uniqueId[11] = (uint8_t)(cpuid2);
    uniqueId[12] = 0;
    uniqueId[13] = 0;
    uniqueId[14] = 0;
    uniqueId[15] = 0;
}

/*
    Responds to a request for node info from CAN devices
*/
void DroneCAN::handle_GetNodeInfo(CanardRxTransfer *transfer)
{
    if (Serial) {
        Serial.print("GetNodeInfo request from");
        Serial.println(transfer->source_node_id);
    }

    uint8_t buffer[UAVCAN_PROTOCOL_GETNODEINFO_RESPONSE_MAX_SIZE];
    struct uavcan_protocol_GetNodeInfoResponse pkt;

    memset(&pkt, 0, sizeof(pkt));

    node_status.uptime_sec = uptime;
    pkt.status = node_status;

    // fill in your major and minor firmware version
    pkt.software_version.major = this->version_major;
    pkt.software_version.minor = this->version_minor;
    pkt.software_version.optional_field_flags = 0;
    pkt.software_version.vcs_commit = this->vcs_commit;
    if (this->vcs_commit != 0) {
        pkt.software_version.optional_field_flags |= UAVCAN_PROTOCOL_SOFTWAREVERSION_OPTIONAL_FIELD_FLAG_VCS_COMMIT;
    }
    pkt.software_version.image_crc = this->image_crc;
    if (this->image_crc != 0) {
        pkt.software_version.optional_field_flags |= UAVCAN_PROTOCOL_SOFTWAREVERSION_OPTIONAL_FIELD_FLAG_IMAGE_CRC;
    }

    // should fill in hardware version
    pkt.hardware_version.major = this->hardware_version_major;
    pkt.hardware_version.minor = this->hardware_version_minor;

    getUniqueID(pkt.hardware_version.unique_id);

    strncpy((char *)pkt.name.data, this->node_name, sizeof(pkt.name.data));
    pkt.name.len = strnlen((char *)pkt.name.data, sizeof(pkt.name.data));

    uint16_t total_size = uavcan_protocol_GetNodeInfoResponse_encode(&pkt, buffer
        CANARD_TAO_ENCODE_ARG(!canfd_default_)
    );

    CanardTxTransfer transfer_object = {
        .transfer_type = CanardTransferTypeResponse,
        .data_type_signature = UAVCAN_PROTOCOL_GETNODEINFO_SIGNATURE,
        .data_type_id = UAVCAN_PROTOCOL_GETNODEINFO_ID,
        .inout_transfer_id = &transfer->transfer_id,
        .priority = transfer->priority,
        .payload = &buffer[0],
        .payload_len = total_size,
#if CANARD_ENABLE_CANFD
        .canfd = canfd_default_,
#endif
    };
    canardRequestOrRespondObj(&canard, transfer->source_node_id, &transfer_object);
}

/*
    handle parameter GetSet request
*/
void DroneCAN::handle_param_GetSet(CanardRxTransfer *transfer)
{
    // Decode the incoming request
    struct uavcan_protocol_param_GetSetRequest req;
    if (uavcan_protocol_param_GetSetRequest_decode(transfer, &req))
    {
        return; // malformed
    }

    IWatchdog.reload();

    // Figure out which parameter they meant
    size_t idx = SIZE_MAX;

    if ((int)req.name.len > 0)
    {
        // Name‐based lookup
        if (Serial) Serial.print("Name based lookup");
        idx = getParameterIndex((const char *)req.name.data, req.name.len);
        if (idx != SIZE_MAX)
        {
            if (Serial) Serial.println(idx);
        }
    }
    // If that failed, try index‐based lookup
    if (idx == SIZE_MAX && req.index < parameters.size())
    {
        idx = req.index;
        if (Serial) {
            Serial.print("Parameter index lookup");
            Serial.println(idx);
        }
    }

    IWatchdog.reload();

    // If it's a _set_ request, apply the new value to RAM and, when
    // persist_on_set_ is enabled (the default), mark it for persisting.
    //
    // The flash write is deliberately NOT done inline here. It is deferred by
    // PARAM_PERSIST_DELAY_MS so that a "write all parameters" burst costs one
    // write instead of one per parameter -- which matters most on L4, where
    // each write is a 2 KB page erase. Unchanged values are skipped entirely,
    // mirroring AP_Periph's set_and_save_ifchanged().
    //
    // With persist_on_set_ false, this stays RAM-only and ExecuteOpcode(SAVE)
    // is the only thing that persists (strict DroneCAN semantics).
    if (idx != SIZE_MAX && req.value.union_tag != UAVCAN_PROTOCOL_PARAM_VALUE_EMPTY)
    {
        auto &p = parameters[idx];
        float set_value = 0.0f;
        bool valid = true;

        switch (req.value.union_tag)  // read the union member the requester actually populated
        {
        case UAVCAN_PROTOCOL_PARAM_VALUE_INTEGER_VALUE:
            set_value = req.value.integer_value;
            break;
        case UAVCAN_PROTOCOL_PARAM_VALUE_REAL_VALUE:
            set_value = req.value.real_value;
            break;
        case UAVCAN_PROTOCOL_PARAM_VALUE_BOOLEAN_VALUE:
            set_value = (req.value.boolean_value) ? 1.0f : 0.0f;
            break;
        default:
            valid = false;  // unsupported type - leave the value untouched
            break;
        }

        if (valid)
        {
            // Clamp against min/max constraints, then update RAM
            if (set_value < p.min_value)
            {
                set_value = p.min_value;
            }
            else if (set_value > p.max_value)
            {
                set_value = p.max_value;
            }

            // Skip-if-unchanged: a GCS "write all" resends every parameter,
            // and rewriting an identical value would cost a flash erase for
            // nothing.
            if (p.value != set_value)
            {
                p.value = set_value;
                if (persist_on_set_)
                {
                    mark_parameters_dirty();
                }
            }
        }
    }

    IWatchdog.reload();

    // Now build the GetSet _response_, always sending one back
    struct uavcan_protocol_param_GetSetResponse rsp;
    memset(&rsp, 0, sizeof(rsp));

    if (idx != SIZE_MAX)
    {
        auto &p = parameters[idx];
        // tag + value
        rsp.value.union_tag = p.type;
        if (p.type == UAVCAN_PROTOCOL_PARAM_VALUE_INTEGER_VALUE)
        {
            rsp.value.integer_value = (int64_t)(p.value + (p.value >= 0 ? 0.5f : -0.5f));
        }
        else if (p.type == UAVCAN_PROTOCOL_PARAM_VALUE_BOOLEAN_VALUE)
        {
            rsp.value.boolean_value = (p.value != 0.0f) ? 1 : 0;
        }
        else // real value
        {
            rsp.value.real_value = p.value;
        }

        // copy name (must pad/zero any unused bytes)
        size_t namelen = strlen(p.name);
        rsp.name.len = namelen;
        memset(rsp.name.data, 0, sizeof(rsp.name.data));
        memcpy(rsp.name.data, p.name, namelen);
    }
    // else idx==SIZE_MAX: leave rsp.name.len=0 / value empty

    // Encode & send
    uint8_t buffer[UAVCAN_PROTOCOL_PARAM_GETSET_RESPONSE_MAX_SIZE];
    uint16_t len = uavcan_protocol_param_GetSetResponse_encode(&rsp, buffer
        CANARD_TAO_ENCODE_ARG(!canfd_default_)
    );
    CanardTxTransfer transfer_object = {
        .transfer_type = CanardTransferTypeResponse,
        .data_type_signature = UAVCAN_PROTOCOL_PARAM_GETSET_SIGNATURE,
        .data_type_id = UAVCAN_PROTOCOL_PARAM_GETSET_ID,
        .inout_transfer_id = &transfer->transfer_id,
        .priority = transfer->priority,
        .payload = &buffer[0],
        .payload_len = len,
#if CANARD_ENABLE_CANFD
        .canfd = canfd_default_,
#endif
    };
    canardRequestOrRespondObj(&canard, transfer->source_node_id, &transfer_object);
}

/*
    handle parameter executeopcode request
*/
void DroneCAN::handle_param_ExecuteOpcode(CanardRxTransfer *transfer)
{
    struct uavcan_protocol_param_ExecuteOpcodeRequest req;
    if (uavcan_protocol_param_ExecuteOpcodeRequest_decode(transfer, &req))
    {
        return;
    }

    bool opcode_ok = true;

    if (req.opcode == UAVCAN_PROTOCOL_PARAM_EXECUTEOPCODE_REQUEST_OPCODE_ERASE)
    {
        // Reset all parameters to defaults
        for (size_t i = 0; i < parameters.size(); i++)
        {
            parameters[i].value = parameters[i].min_value; // Or some default value
        }
        // Persist the reset so an ERASE survives a reboot, the same way a
        // parameter write does. AP_Periph's ERASE is likewise persistent.
        mark_parameters_dirty();
        opcode_ok = flush_parameters();
    }

    if (req.opcode == UAVCAN_PROTOCOL_PARAM_EXECUTEOPCODE_REQUEST_OPCODE_SAVE)
    {
        // Persist everything now. Still the only thing that persists when
        // persist_on_set_ is false; with it enabled, this just forces the
        // pending coalesced flush to happen immediately.
        mark_parameters_dirty();
        opcode_ok = flush_parameters();
        if (!opcode_ok && Serial)
        {
            Serial.println("Storage: save_all failed");
        }
    }

    struct uavcan_protocol_param_ExecuteOpcodeResponse pkt;
    memset(&pkt, 0, sizeof(pkt));

    // Report the real outcome so the requester learns about a failed write
    pkt.ok = opcode_ok;

    uint8_t buffer[UAVCAN_PROTOCOL_PARAM_EXECUTEOPCODE_RESPONSE_MAX_SIZE];
    uint16_t total_size = uavcan_protocol_param_ExecuteOpcodeResponse_encode(&pkt, buffer
        CANARD_TAO_ENCODE_ARG(!canfd_default_)
    );

    CanardTxTransfer transfer_object = {
        .transfer_type = CanardTransferTypeResponse,
        .data_type_signature = UAVCAN_PROTOCOL_PARAM_EXECUTEOPCODE_SIGNATURE,
        .data_type_id = UAVCAN_PROTOCOL_PARAM_EXECUTEOPCODE_ID,
        .inout_transfer_id = &transfer->transfer_id,
        .priority = transfer->priority,
        .payload = &buffer[0],
        .payload_len = total_size,
#if CANARD_ENABLE_CANFD
        .canfd = canfd_default_,
#endif
    };
    canardRequestOrRespondObj(&canard, transfer->source_node_id, &transfer_object);
}

/*
    handle a RestartNode request. Validates the magic number, sends an
    ACK (RestartNode.Response) addressed back to the requester, flushes it
    to the wire, and only then resets. A response with ok=false is returned
    (and the node keeps running) if the magic number is wrong.
*/
void DroneCAN::handle_RestartNode(CanardRxTransfer *transfer)
{
    struct uavcan_protocol_RestartNodeRequest req;
    bool ok = false;
    if (uavcan_protocol_RestartNodeRequest_decode(transfer, &req) == 0)
    {
        ok = (req.magic_number == UAVCAN_PROTOCOL_RESTARTNODE_REQUEST_MAGIC_NUMBER);
    }

    uavcan_protocol_RestartNodeResponse pkt{};
    pkt.ok = ok;

    uint8_t buffer[UAVCAN_PROTOCOL_RESTARTNODE_RESPONSE_MAX_SIZE];
    uint16_t len = uavcan_protocol_RestartNodeResponse_encode(&pkt, buffer
        CANARD_TAO_ENCODE_ARG(!canfd_default_)
    );
    CanardTxTransfer transfer_object = {
        .transfer_type = CanardTransferTypeResponse,
        .data_type_signature = UAVCAN_PROTOCOL_RESTARTNODE_SIGNATURE,
        .data_type_id = UAVCAN_PROTOCOL_RESTARTNODE_ID,
        .inout_transfer_id = &transfer->transfer_id,
        .priority = transfer->priority,
        .payload = &buffer[0],
        .payload_len = len,
#if CANARD_ENABLE_CANFD
        .canfd = canfd_default_,
#endif
    };
    canardRequestOrRespondObj(&canard, transfer->source_node_id, &transfer_object);

    if (!ok)
    {
        // Bad magic: we've ACKed with ok=false; do not reset.
        return;
    }

    // Persist any coalesced parameter changes before we lose RAM. Without
    // this, a set immediately followed by a restart would be discarded.
    flush_parameters();

    // Push the ACK out before resetting -- canardRequestOrRespondObj only
    // queues the frames; NVIC_SystemReset() would drop them otherwise.
    uint8_t count = 50;
    while (count--)
    {
        processTx();
        delay(1);
    }

    if (Serial) Serial.println("Reset..");
    NVIC_SystemReset();
}

/*
    Read parameter storage and set the current parameter list to the read values.
    On first boot (no valid data in flash) the code defaults are written to flash
    so they persist immediately.
*/
void DroneCAN::read_parameter_memory()
{
#ifdef DRONECAN_NO_PARAMETER_STORAGE
    // RAM-only parameters: the code defaults stand
#else
    // Build a flat array of current values so the storage layer can fill it in.
    // If storage has no valid data the array (and thus our defaults) stays untouched.
    std::vector<float> values(parameters.size());
    for (size_t i = 0; i < parameters.size(); i++)
    {
        values[i] = parameters[i].value;
    }

    const uint32_t sig = parameter_signature();

    if (DroneCAN_Storage::load(values.data(), values.size(), storage_page_,
                               storage_instance(), sig))
    {
        for (size_t i = 0; i < parameters.size(); i++)
        {
            parameters[i].value = values[i];
        }
    }
    else
    {
        // No valid data in flash, or a firmware update changed the parameter
        // layout — save the code defaults so they survive reboots even if the
        // user never triggers a CAN save.
        if (!DroneCAN_Storage::save_all(values.data(), values.size(), storage_page_,
                                        storage_instance(), sig))
        {
            if (Serial) Serial.println("Storage: failed to write parameter defaults");
        }
    }
#endif
}

/*
    Signature over the current parameter name list. Stored alongside the
    values so that a firmware update which renames, reorders, or resizes the
    parameter set invalidates the old contents instead of silently
    reassigning values to the wrong parameters.
*/
uint32_t DroneCAN::parameter_signature() const
{
    uint32_t sig = DroneCAN_Storage::signature_begin();
    for (const auto &p : parameters)
    {
        sig = DroneCAN_Storage::signature_feed(sig, p.name);
    }
    return sig;
}

/*
    Get a parameter from storage by name
    Only handles float return values
    returns __FLT_MIN__ if no parameter found with the provided name
*/
float DroneCAN::getParameter(const char *name)
{
    size_t idx = getParameterIndex(name, strlen(name));
    if (idx != SIZE_MAX)
    {
        return parameters[idx].value;
    }
    return __FLT_MIN__;
}

/*
    Helper function to find parameter index by name
    Returns SIZE_MAX if not found
*/
size_t DroneCAN::getParameterIndex(const char *name, size_t name_len)
{
    for (size_t i = 0; i < parameters.size(); i++)
    {
        auto &p = parameters[i];
        if (name_len == strlen(p.name) &&
            memcmp(name, p.name, name_len) == 0)
        {
            return i;
        }
    }
    return SIZE_MAX;
}

/*
    Helper function to set parameter by index with validation and persistence
*/
void DroneCAN::setParameterByIndex(size_t idx, float value)
{
    if (idx >= parameters.size())
    {
        return;
    }

    auto &p = parameters[idx];

    // Validate against min/max constraints
    if (value < p.min_value)
    {
        value = p.min_value;
    }
    else if (value > p.max_value)
    {
        value = p.max_value;
    }

    // Nothing to do if the value is already what was asked for -- skipping
    // saves a flash write (a full page erase on L4).
    if (parameters[idx].value == value)
    {
        return;
    }

    // Set value and persist to storage. This is the direct C++ API, so the
    // caller asked for this write explicitly: persist immediately rather
    // than going through the coalescing delay used for CAN param writes.
    parameters[idx].value = value;
#ifndef DRONECAN_NO_PARAMETER_STORAGE
    if (!DroneCAN_Storage::save(idx, value, parameters.size(), storage_page_,
                                storage_instance(), parameter_signature()))
    {
        if (Serial) Serial.println("Storage: parameter save failed");
    }
#endif
}

/*
    Set a parameter from storage by name
    Values get stored as floats and persisted to flash
    returns -1 if storage failed, 0 if good
*/
int DroneCAN::setParameter(const char *name, float value)
{
    size_t idx = getParameterIndex(name, strlen(name));
    if (idx != SIZE_MAX)
    {
        setParameterByIndex(idx, value);
        return 0;
    }
    return -1;
}

/*
    handle a DNA allocation packet
*/
int DroneCAN::handle_DNA_Allocation(CanardRxTransfer *transfer)
{
    if (canardGetLocalNodeID(&canard) != CANARD_BROADCAST_NODE_ID)
    {
        // already allocated
        return 0;
    }

    if (Serial) Serial.println("We got a node ID message back");

    // Rule C - updating the randomized time interval
    DNA.send_next_node_id_allocation_request_at_ms =
        millis() + UAVCAN_PROTOCOL_DYNAMIC_NODE_ID_ALLOCATION_MIN_REQUEST_PERIOD_MS +
        (random() % UAVCAN_PROTOCOL_DYNAMIC_NODE_ID_ALLOCATION_MAX_FOLLOWUP_DELAY_MS);

    if (transfer->source_node_id == CANARD_BROADCAST_NODE_ID)
    {
        if (Serial) Serial.println("Allocation request from another allocatee\n");
        DNA.node_id_allocation_unique_id_offset = 0;
        return 0;
    }

    // Copying the unique ID from the message
    struct uavcan_protocol_dynamic_node_id_Allocation msg;

    uavcan_protocol_dynamic_node_id_Allocation_decode(transfer, &msg);

    // Obtaining the local unique ID
    uint8_t my_unique_id[sizeof(msg.unique_id.data)];
    getUniqueID(my_unique_id);

    // Matching the received UID against the local one
    if (memcmp(msg.unique_id.data, my_unique_id, msg.unique_id.len) != 0)
    {
        if (Serial) Serial.println("DNA failed this time");
        DNA.node_id_allocation_unique_id_offset = 0;
        // No match, return
        return 0;
    }

    if (msg.unique_id.len < sizeof(msg.unique_id.data))

    {
        // The allocator has confirmed part of unique ID, switching to
        // the next stage and updating the timeout.
        DNA.node_id_allocation_unique_id_offset = msg.unique_id.len;
        DNA.send_next_node_id_allocation_request_at_ms -= UAVCAN_PROTOCOL_DYNAMIC_NODE_ID_ALLOCATION_MIN_REQUEST_PERIOD_MS;
        if (Serial) Serial.println("second stage Node ID allocation");
    }
    else
    {
        // Allocation complete - copying the allocated node ID from the message
        canardSetLocalNodeID(&canard, msg.node_id);
        if (Serial) {
            Serial.print("Node ID allocated: ");
            Serial.println(msg.node_id);
        }
    }
    return 0;
}

/*
    ask for a dynamic node allocation
*/
void DroneCAN::request_DNA()
{

    // see if we are still doing DNA
    if (canardGetLocalNodeID(&canard) != CANARD_BROADCAST_NODE_ID)
    {
        return;
    }

    // we're still waiting for a DNA allocation of our node ID
    if (millis() < DNA.send_next_node_id_allocation_request_at_ms)
    {
        return;
    }

    const uint32_t now = millis();
    static uint8_t node_id_allocation_transfer_id = 0;

    DNA.send_next_node_id_allocation_request_at_ms =
        now + UAVCAN_PROTOCOL_DYNAMIC_NODE_ID_ALLOCATION_MIN_REQUEST_PERIOD_MS +
        (random() % UAVCAN_PROTOCOL_DYNAMIC_NODE_ID_ALLOCATION_MAX_FOLLOWUP_DELAY_MS);

    // Structure of the request is documented in the DSDL definition
    // See http://uavcan.org/Specification/6._Application_level_functions/#dynamic-node-id-allocation
    uint8_t allocation_request[CANARD_CAN_FRAME_MAX_DATA_LEN - 1];
    uint8_t pref_node_id = (uint8_t)(this->get_preferred_node_id() << 1U);

    if (Serial) {
        Serial.print("Requesting ID ");
        Serial.println(pref_node_id / 2); // not sure why this is over 2 .. something to do with the bit shifting but this is what it actually sets
    }

    allocation_request[0] = pref_node_id;

    if (DNA.node_id_allocation_unique_id_offset == 0)
    {
        allocation_request[0] |= 1; // First part of unique ID
    }

    uint8_t my_unique_id[16];
    getUniqueID(my_unique_id);

    static const uint8_t MaxLenOfUniqueIDInRequest = 6;
    uint8_t uid_size = (uint8_t)(16 - DNA.node_id_allocation_unique_id_offset);

    if (uid_size > MaxLenOfUniqueIDInRequest)
    {
        uid_size = MaxLenOfUniqueIDInRequest;
    }
    if (uid_size + DNA.node_id_allocation_unique_id_offset > 16)
    {
        uid_size = 16 - DNA.node_id_allocation_unique_id_offset;
    }

    memmove(&allocation_request[1], &my_unique_id[DNA.node_id_allocation_unique_id_offset], uid_size);

    // Broadcasting the request
    CanardTxTransfer transfer_object = {
        .transfer_type = CanardTransferTypeBroadcast,
        .data_type_signature = UAVCAN_PROTOCOL_DYNAMIC_NODE_ID_ALLOCATION_SIGNATURE,
        .data_type_id = UAVCAN_PROTOCOL_DYNAMIC_NODE_ID_ALLOCATION_ID,
        .inout_transfer_id = &node_id_allocation_transfer_id,
        .priority = CANARD_TRANSFER_PRIORITY_LOW,
        .payload = &allocation_request[0],
        .payload_len = (uint16_t)(uid_size + 1),
#if CANARD_ENABLE_CANFD
        .canfd = canfd_default_,
#endif
    };
    const int16_t bcast_res = canardBroadcastObj(&canard, &transfer_object);
    if (bcast_res < 0)
    {
        if (Serial) {
            Serial.print("Could not broadcast ID allocation req; error");
            Serial.println(bcast_res);
        }
    }

    // Preparing for timeout; if response is received, this value will be updated from the callback.
    DNA.node_id_allocation_unique_id_offset = 0;
}

/*
    handle a BeginFirmwareUpdate request from a management tool like DroneCAN GUI tool or MissionPlanner

    There are multiple ways to handle firmware update over DroneCAN:

    1) on BeginFirmwareUpdate reboot to the bootloader, and implement
        the firmware upudate process in the bootloader. This is good on
        boards with smaller amounts of flash

    2) if you have enough flash for 2 copies of your firmware then you
        can use an A/B scheme, where the new firmware is saved to the
        inactive flash region and a tag is used to indicate which
        firmware to boot next time

    3) you could write the firmware to secondary storage (such as a
        microSD) and the bootloader would flash it on next boot

    In this example firmware we will write it to a file
    newfirmware.bin, which is option 3

    Note that you cannot rely on the form of the filename. The client
    may hash the filename before sending
 */

/*
    Make sure every write to BOOTCOM has reached RAM before the reset.

    On STM32H7, BOOTCOM is in DTCM, which has ECC. A write narrower than an
    ECC word is held in a buffer and only completed by the next write to the
    same RAM, and a reset discards it. The app keeps its own data in AXI SRAM,
    so nothing else writes DTCM between filling BOOTCOM and NVIC_SystemReset():
    the last bytes written (the end of the path) were lost, and the bootloader
    read a truncated path. A full-width, aligned write to a spare word at the
    end of the 256-byte BOOTCOM region commits whatever is buffered without
    leaving anything new pending. Harmless where there's no ECC (L4).
*/
static void commit_bootcom_writes()
{
    volatile uint64_t *spare = (volatile uint64_t *)(0x20000000u + 0x100u - sizeof(uint64_t));
    *spare = 0;
    (void)*spare;
    __DSB();
}

void DroneCAN::handle_begin_firmware_update(CanardRxTransfer *transfer)
{
    if (Serial) Serial.println("Update request received");

    auto *comms = (struct app_bootloader_comms *)0x20000000;

    if (comms->magic != APP_BOOTLOADER_COMMS_MAGIC)
    {
        memset(comms, 0, sizeof(*comms));
    }
    comms->magic = APP_BOOTLOADER_COMMS_MAGIC;

    uavcan_protocol_file_BeginFirmwareUpdateRequest req;
    if (uavcan_protocol_file_BeginFirmwareUpdateRequest_decode(transfer, &req))
    {
        return;
    }

    comms->server_node_id = req.source_node_id;
    if (comms->server_node_id == 0)
    {
        comms->server_node_id = transfer->source_node_id;
    }
    memcpy(comms->path, req.image_file_remote_path.path.data, req.image_file_remote_path.path.len);
    comms->my_node_id = canardGetLocalNodeID(&canard);
    commit_bootcom_writes();

    uint8_t buffer[UAVCAN_PROTOCOL_FILE_BEGINFIRMWAREUPDATE_RESPONSE_MAX_SIZE];
    uavcan_protocol_file_BeginFirmwareUpdateResponse reply{};
    reply.error = UAVCAN_PROTOCOL_FILE_BEGINFIRMWAREUPDATE_RESPONSE_ERROR_OK;

    uint16_t total_size = uavcan_protocol_file_BeginFirmwareUpdateResponse_encode(&reply, buffer
        CANARD_TAO_ENCODE_ARG(!canfd_default_)
    );
    static uint8_t transfer_id;
    CanardTxTransfer transfer_object = {
        .transfer_type = CanardTransferTypeResponse,
        .data_type_signature = UAVCAN_PROTOCOL_FILE_BEGINFIRMWAREUPDATE_SIGNATURE,
        .data_type_id = UAVCAN_PROTOCOL_FILE_BEGINFIRMWAREUPDATE_ID,
        .inout_transfer_id = &transfer->transfer_id,
        .priority = transfer->priority,
        .payload = &buffer[0],
        .payload_len = total_size,
#if CANARD_ENABLE_CANFD
        .canfd = canfd_default_,
#endif
    };
    const auto res = canardRequestOrRespondObj(&canard,
                                               transfer->source_node_id,
                                               &transfer_object);

    uint8_t count = 50;
    while (count--)
    {
        processTx();
        delay(1);
    }

    NVIC_SystemReset();
}

/*
    Bootloader-side entry point: prime the FileRead client to download an
    image from `server_node_id` at `remote_path`. Subsequent send_firmware_read()
    calls (driven from the bootloader main loop) will pull chunks; chunks are
    delivered to the registered firmware_write_cb.
*/
void DroneCAN::begin_firmware_download(uint8_t server_node_id, const char *remote_path)
{
    // A reply to a read from an earlier attempt can still be on its way, so
    // keep the transfer ID sequence and its quarantine going (see
    // send_firmware_read()); restarting the IDs at 0 would let it alias.
    abandon_firmware_read();
    const uint8_t transfer_id = fwupdate.transfer_id;
    memset(&fwupdate, 0, sizeof(fwupdate));
    fwupdate.transfer_id = transfer_id;
    fwupdate.node_id = server_node_id;
    strncpy(fwupdate.path, remote_path, sizeof(fwupdate.path) - 1);
}

void DroneCAN::firmware_download_finish()
{
    abandon_firmware_read();
    fwupdate.node_id = 0;
}

/*
    The read in flight got no reply in time and is given up on. Its reply may
    still come, so its transfer ID is quarantined: see send_firmware_read().
*/
void DroneCAN::abandon_firmware_read()
{
    if (fwupdate.read_in_flight)
    {
        fw_tid_quarantined_ |= 1UL << fwupdate.read_tid;
        fw_tid_abandoned_ms_[fwupdate.read_tid] = millis();
        fwupdate.read_in_flight = false;
    }
}

/*
    send a read for a firmware update. This asks the client (firmware
    server) for a piece of the new firmware

    A reply is matched to its read by the 5-bit transfer ID alone, and the
    FileRead response doesn't carry the offset. A read that times out is
    retried with the next ID, but its reply can still arrive. If it arrived
    32 reads later it would carry the ID of the read then in flight, and be
    taken as that read's data: written at the wrong offset, or, if short,
    taken for EOF, committing a partial image. So the ID of a read given up
    on is not reused until FW_TID_QUARANTINE_MS has passed.
*/
void DroneCAN::send_firmware_read(void)
{
    uint32_t now = millis();
    if (now - fwupdate.last_read_ms < 750)
    {
        // the server may still be responding
        return;
    }
    fwupdate.last_read_ms = now;

    // No reply in 750 ms: this read replaces the one in flight.
    abandon_firmware_read();

    // Skip transfer IDs still in quarantine. If every one is, the server is
    // answering nothing in time; wait rather than risk a match.
    uint8_t skipped = 0;
    while (fw_tid_quarantined_ & (1UL << fwupdate.transfer_id))
    {
        if (now - fw_tid_abandoned_ms_[fwupdate.transfer_id] >= FW_TID_QUARANTINE_MS)
        {
            fw_tid_quarantined_ &= ~(1UL << fwupdate.transfer_id);
            break;
        }
        if (++skipped == 32)
        {
            return;
        }
        fwupdate.transfer_id = (fwupdate.transfer_id + 1) % 32;
    }

    uint8_t buffer[UAVCAN_PROTOCOL_FILE_READ_REQUEST_MAX_SIZE];

    struct uavcan_protocol_file_ReadRequest pkt;
    memset(&pkt, 0, sizeof(pkt));

    pkt.path.path.len = strlen((const char *)fwupdate.path);
    pkt.offset = fwupdate.offset;
    memcpy(pkt.path.path.data, fwupdate.path, pkt.path.path.len);

    uint16_t total_size = uavcan_protocol_file_ReadRequest_encode(&pkt, buffer
        CANARD_TAO_ENCODE_ARG(!canfd_default_)
    );

    CanardTxTransfer transfer_object = {
        .transfer_type = CanardTransferTypeRequest,
        .data_type_signature = UAVCAN_PROTOCOL_FILE_READ_SIGNATURE,
        .data_type_id = UAVCAN_PROTOCOL_FILE_READ_ID,
        .inout_transfer_id = &fwupdate.transfer_id,
        .priority = CANARD_TRANSFER_PRIORITY_HIGH,
        .payload = &buffer[0],
        .payload_len = total_size,
#if CANARD_ENABLE_CANFD
        .canfd = canfd_default_,
#endif
    };
    const uint8_t read_tid = fwupdate.transfer_id;
    if (canardRequestOrRespondObj(&canard, fwupdate.node_id, &transfer_object) > 0)
    {
        fwupdate.read_tid = read_tid;
        fwupdate.read_in_flight = true;
    }
}

/*
    handle response to send_firmware_read()
*/
void DroneCAN::handle_file_read_response(CanardRxTransfer *transfer)
{
    if (!fwupdate.read_in_flight ||
        transfer->transfer_id != fwupdate.read_tid ||
        transfer->source_node_id != fwupdate.node_id)
    {
        /* not for the read in flight */
        return;
    }
    struct uavcan_protocol_file_ReadResponse pkt;
    if (uavcan_protocol_file_ReadResponse_decode(transfer, &pkt))
    {
        /* bad packet */
        return;
    }
    fwupdate.read_in_flight = false;
    if (pkt.error.value != UAVCAN_PROTOCOL_FILE_ERROR_OK)
    {
        /* read failed */
        fwupdate.node_id = 0;
        return;
    }

    /* Persist this chunk if a write hook is registered (bootloader).
       Without a hook the data is dropped, matching prior behavior. */
    if (firmware_write_cb != nullptr && pkt.data.len > 0)
    {
        firmware_write_cb(fwupdate.offset, pkt.data.data, pkt.data.len);
    }

    fwupdate.offset += pkt.data.len;

    /* trigger a new read */
    fwupdate.last_read_ms = 0;
}

/*
    send the 1Hz NodeStatus message. This is what allows a node to show
    up in the DroneCAN GUI tool and in the flight controller logs
*/
void DroneCAN::send_NodeStatus(void)
{
    uint8_t buffer[UAVCAN_PROTOCOL_GETNODEINFO_RESPONSE_MAX_SIZE];

    node_status.uptime_sec = uptime++;
    node_status.sub_mode = 0;

    if (node_status_override_active)
    {
        /* Caller-supplied state takes precedence. Used by the bootloader
           to surface a flash-erase / write failure on the GCS node list. */
        node_status.health = node_status_override_health;
        node_status.mode   = node_status_override_mode;
        node_status.vendor_specific_status_code = node_status_override_vssc;
    }
    else
    {
        node_status.health = UAVCAN_PROTOCOL_NODESTATUS_HEALTH_OK;
        node_status.mode = UAVCAN_PROTOCOL_NODESTATUS_MODE_OPERATIONAL;
        node_status.vendor_specific_status_code = 0;

        /*
          when doing a firmware update put the size in kbytes in VSSC so
          the user can see how far it has reached
         */
        if (fwupdate.node_id != 0)
        {
            node_status.vendor_specific_status_code = fwupdate.offset / 1024;
            node_status.mode = UAVCAN_PROTOCOL_NODESTATUS_MODE_SOFTWARE_UPDATE;
        }
    }

    uint32_t len = uavcan_protocol_NodeStatus_encode(&node_status, buffer
        CANARD_TAO_ENCODE_ARG(!canfd_default_)
    );

    // we need a static variable for the transfer ID. This is
    // incremeneted on each transfer, allowing for detection of packet
    // loss
    static uint8_t transfer_id;

    CanardTxTransfer transfer_object = {
        .transfer_type = CanardTransferTypeBroadcast,
        .data_type_signature = UAVCAN_PROTOCOL_NODESTATUS_SIGNATURE,
        .data_type_id = UAVCAN_PROTOCOL_NODESTATUS_ID,
        .inout_transfer_id = &transfer_id,
        .priority = CANARD_TRANSFER_PRIORITY_LOW,
        .payload = buffer,
        .payload_len = (uint16_t)len,
#if CANARD_ENABLE_CANFD
        .canfd = canfd_default_,
#endif
    };
    canardBroadcastObj(&canard, &transfer_object);
}

/*
    Handle re-occurring slow pace tasks
*/
void DroneCAN::process1HzTasks(uint64_t timestamp_usec)
{
    /*
      Purge transfers that are no longer transmitted. This can free up some memory
    */
    canardCleanupStaleTransfers(&canard, timestamp_usec);

    /*
      Transmit the node status message
    */
    send_NodeStatus();

    /*
      Request DNA node ID allocation if we don't have one yet
    */
    request_DNA();
}

/*
    Send any packets currently waiting with Canard
*/
void DroneCAN::processTx()
{
    const uint8_t port = (uint8_t)port_;
    for (const CanardCANFrame *txf = NULL; (txf = canardPeekTxQueue(&canard)) != NULL;)
    {
        if (!CANSend(txf, port))
        {
            // Driver couldn't accept the frame (TX FIFO full / bus-off);
            // leave it queued and retry next cycle so multi-frame transfers
            // don't end up split across the bus with missing intermediate frames.
            break;
        }
        canardPopTxQueue(&canard);
    }
}

/*
    Look at our mailbox
*/
void DroneCAN::processRx()
{
    const uint64_t timestamp = micros();
    const uint8_t port = (uint8_t)port_;
    if (CANMsgAvail(port))
    {
        CANReceive(&CAN_rx_msg, port);
        int ret = canardHandleRxFrame(&canard, &CAN_rx_msg, timestamp);
        if (ret < 0)
        {
            // Serial.print("Canard RX fail");
            // Serial.println(ret);
        }
    }
}

/*
    Send a debug message over CAN
*/
void DroneCAN::debug(const char *msg, uint8_t level)
{
    uavcan_protocol_debug_LogMessage pkt{};
    pkt.level.value = level;
    pkt.text.len = strlen(msg);
    strncpy((char *)pkt.text.data, msg, pkt.text.len);

    uint8_t buffer[UAVCAN_PROTOCOL_DEBUG_LOGMESSAGE_MAX_SIZE];
    uint32_t len = uavcan_protocol_debug_LogMessage_encode(&pkt, buffer
        CANARD_TAO_ENCODE_ARG(!canfd_default_)
    );
    static uint8_t transfer_id;
    CanardTxTransfer transfer_object = {
        .transfer_type = CanardTransferTypeBroadcast,
        .data_type_signature = UAVCAN_PROTOCOL_DEBUG_LOGMESSAGE_SIGNATURE,
        .data_type_id = UAVCAN_PROTOCOL_DEBUG_LOGMESSAGE_ID,
        .inout_transfer_id = &transfer_id,
        .priority = CANARD_TRANSFER_PRIORITY_LOW,
        .payload = buffer,
        .payload_len = (uint16_t)len,
#if CANARD_ENABLE_CANFD
        .canfd = canfd_default_,
#endif
    };
    canardBroadcastObj(&canard, &transfer_object);
}

/*
    Bare minimum callback function for DroneCAN library requirements
*/
void DroneCANonTransferReceived(DroneCAN &dronecan, CanardInstance *ins, CanardRxTransfer *transfer)
{
    if (transfer->transfer_type == CanardTransferTypeBroadcast)
    {
        // check if we want to handle a specific broadcast message
        switch (transfer->data_type_id)
        {
        case UAVCAN_PROTOCOL_DYNAMIC_NODE_ID_ALLOCATION_ID:
        {
            dronecan.handle_DNA_Allocation(transfer);
            break;
        }
        }
    }
    // switch on data type ID to pass to the right handler function
    else if (transfer->transfer_type == CanardTransferTypeRequest)
    {
        // check if we want to handle a specific service request
        switch (transfer->data_type_id)
        {
        case UAVCAN_PROTOCOL_GETNODEINFO_ID:
        {
            dronecan.handle_GetNodeInfo(transfer);
            break;
        }
        case UAVCAN_PROTOCOL_RESTARTNODE_ID:
        {
            dronecan.handle_RestartNode(transfer);
            break;
        }
        case UAVCAN_PROTOCOL_PARAM_GETSET_ID:
        {
            dronecan.handle_param_GetSet(transfer);
            break;
        }
        case UAVCAN_PROTOCOL_PARAM_EXECUTEOPCODE_ID:
        {
            dronecan.handle_param_ExecuteOpcode(transfer);
            break;
        }
        case UAVCAN_PROTOCOL_FILE_BEGINFIRMWAREUPDATE_ID:
        {
            dronecan.handle_begin_firmware_update(transfer);
            break;
        }
        }
    }
}

/*
    Bare minimum message signing required for DroneCAN library
*/
bool DroneCANshouldAcceptTransfer(const CanardInstance *ins,
                                  uint64_t *out_data_type_signature,
                                  uint16_t data_type_id,
                                  CanardTransferType transfer_type,
                                  uint8_t source_node_id)
{
    if (transfer_type == CanardTransferTypeRequest)
    {
        // Check if we want to handle a specific service request
        switch (data_type_id)
        {
        case UAVCAN_PROTOCOL_GETNODEINFO_ID:
        {
            *out_data_type_signature = UAVCAN_PROTOCOL_GETNODEINFO_REQUEST_SIGNATURE;
            return true;
        }
        case UAVCAN_PROTOCOL_PARAM_GETSET_ID:
        {
            *out_data_type_signature = UAVCAN_PROTOCOL_PARAM_GETSET_SIGNATURE;
            return true;
        }
        case UAVCAN_PROTOCOL_PARAM_EXECUTEOPCODE_ID:
        {
            *out_data_type_signature = UAVCAN_PROTOCOL_PARAM_EXECUTEOPCODE_SIGNATURE;
            return true;
        }
        case UAVCAN_PROTOCOL_FILE_BEGINFIRMWAREUPDATE_ID:
        {
            *out_data_type_signature = UAVCAN_PROTOCOL_FILE_BEGINFIRMWAREUPDATE_SIGNATURE;
            return true;
        }
        case UAVCAN_PROTOCOL_FILE_READ_ID:
        {
            *out_data_type_signature = UAVCAN_PROTOCOL_FILE_READ_SIGNATURE;
            return true;
        }
        case UAVCAN_PROTOCOL_RESTARTNODE_ID:
        {
            *out_data_type_signature = UAVCAN_PROTOCOL_RESTARTNODE_SIGNATURE;
            return true;
        }
        }
    }

    if (transfer_type == CanardTransferTypeResponse)
    {
        // Check if we want to handle a specific service response
        switch (data_type_id)
        {
        case UAVCAN_PROTOCOL_FILE_READ_ID:
        {
            *out_data_type_signature = UAVCAN_PROTOCOL_FILE_READ_SIGNATURE;
            return true;
        }
        case UAVCAN_PROTOCOL_PARAM_GETSET_ID:
        {
            *out_data_type_signature = UAVCAN_PROTOCOL_PARAM_GETSET_SIGNATURE;
            return true;
        }
        }
    }

    if (transfer_type == CanardTransferTypeBroadcast)
    {
        // Check if we want to handle a specific broadcast packet
        switch (data_type_id)
        {
        case UAVCAN_PROTOCOL_DYNAMIC_NODE_ID_ALLOCATION_ID:
        {
            *out_data_type_signature = UAVCAN_PROTOCOL_DYNAMIC_NODE_ID_ALLOCATION_SIGNATURE;
            return true;
        }
        case UAVCAN_PROTOCOL_DEBUG_LOGMESSAGE_ID:
        {
            *out_data_type_signature = UAVCAN_PROTOCOL_DEBUG_LOGMESSAGE_SIGNATURE;
            return true;
        }
        case UAVCAN_PROTOCOL_DEBUG_KEYVALUE_ID:
        {
            *out_data_type_signature = UAVCAN_PROTOCOL_DEBUG_KEYVALUE_SIGNATURE;
            return true;
        }
        }
    }
    return false;
}