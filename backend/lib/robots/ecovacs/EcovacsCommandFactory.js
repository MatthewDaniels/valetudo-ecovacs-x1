const EcovacsRosMessageDecoder = require("./EcovacsRosMessageDecoder");

/**
 * Builds the raw request/payload bytes for the X1 control commands.
 *
 * ⚠ VARIANT NOTE (2026-11-26): the X1 family ships different service layouts per
 * variant/firmware. The original layouts below were recovered empirically on an
 * X1 Plus (n4gstt). On the X1 Pro (zj2102-x3-t10, fw 2.4.481) the vendor services
 * reject those bytes with "Buffer Overrun"; the authoritative layouts for that
 * variant come from its own ROS python service definitions
 * (fw rootfs usr/lib/python2.7/site-packages/{task,setting,audio}/...), which this
 * factory now uses. If another variant needs support, make the definition text a
 * constructor/robot parameter instead of editing in place.
 *
 * X1 Pro fw 2.4.481 layouts (from task/srv/_WorkManage.py, setting/srv/_SettingManage.py,
 * audio/msg/_AudioPlay.py; md5s 07877d0b…, 07877d0b-combined, 721995c8…):
 *   /task/WorkManage request: managetype@0, workType@1, WorkData@2; 38-byte empty tail.
 *     CleanWorkData: ids(u32+), customAreas(u32 + 8B each), cycles(u32+), states(u32+).
 *     ExtraWorkData: ids(u32+), poses(u32 + Header+12B each), remotes(7B), states(u32+).
 *   /setting/SettingManage request AND response body: manageType@0, settingType@1,
 *     SettingData@2 (36 bytes): customSetting@2-3, blocktime@4-18 (isOn, start DateTime
 *     7B, end DateTime 7B), mopMode@19, waterLevel@20, fanMode mode@21 isSilent@22,
 *     aiSetting isOn@23 + u32 len@24-27, mopChange@28-35, SlOnOff@36, AcOnOff@37.
 *   /audio/AudioPlay message: uint8 audiomode @0, uint8 value @1 (2 bytes).
 */
class EcovacsCommandFactory {
    constructor() {
        this.workManage = new EcovacsRosMessageDecoder({
            type: "task/WorkManageRequest",
            text: WORK_MANAGE_REQUEST_TEXT
        });
    }

    // ---- /task/WorkManage (service) -------------------------------------------------

    /**
     * @param {number} manageType EcovacsCommandFactory.WORK_CONTROL
     * @param {number} workType EcovacsCommandFactory.WORK_TYPE
     * @param {object} [data] WorkData overrides (cleanData.ids, extraWorkData.poses, ...)
     * @returns {{service: string, request: Buffer, md5sum: string}}
     */
    workManageCommand(manageType, workType, data) {
        let request = this.workManage.encode({
            managetype: manageType,
            workType: workType,
            data: data ?? {}
        });

        // X1 Pro (fw 2.4.481): the vendor service requires the request frame to carry
        // 74 bytes PLUS the encoded variable-array content ("Buffer Overrun" otherwise —
        // empirically mapped 2026-11-26/27: empty frame 74 bytes, +1 byte per array
        // content byte; trailing bytes beyond the parsed struct are ignored). The ROS
        // encoding of an empty WorkData is 37 bytes, so appending 37 zero bytes always
        // satisfies the requirement regardless of content.
        request = Buffer.concat([request, Buffer.alloc(37)]);

        return { service: WORK_MANAGE_SERVICE, request: request, md5sum: "*" };
    }

    /**
     * App-exact task-start frame (cleanSegments / cleanZones). Captured from the vendor
     * app's own loopback TCPROS traffic 2026-11-28 (see evidence/2026-11-26-workmanage-re/
     * CAPTURE-2026-11-28.md): after [managetype][workType] the app inserts a 16-char
     * microsecond-epoch timestamp string, then the CleanWorkData, then a fixed footer
     * (37 zeros, magic `20 7f 00 64 5e 7f`, 9 zeros) whose magic sits 15 bytes before EOF.
     * Without the string prefix the vendor misparses every following field by one slot
     * (the accepted-but-inert mechanism for zone cleans).
     *
     * @param {number} workType EcovacsCommandFactory.WORK_TYPE
     * @param {object} data WorkData overrides (cleanData.ids, cleanData.customAreas, ...)
     * @returns {{service: string, request: Buffer, md5sum: string}}
     */
    workManageTaskStartCommand(workType, data) {
        let request = this.workManage.encode({
            managetype: WORK_CONTROL.START,
            workType: workType,
            data: data ?? {}
        });

        const ts = BUILD_TIMESTAMP_STRING();
        const prefix = Buffer.alloc(4);
        prefix.writeUInt32LE(ts.length, 0);

        request = Buffer.concat([
            request.subarray(0, 2),      // [managetype][workType]
            prefix,
            Buffer.from(ts, "ascii"),
            request.subarray(2),         // CleanWorkData
            // The encoder always emits an (empty) extraWorkData after cleanData = 19 zero
            // bytes (ids+poses counts, 7B remotes, states count). The app's task-start
            // frames carry a 37-byte zero run between the CleanWorkData fields and the
            // magic footer (control frames use 53); 19 + 18 = 37 reproduces it.
            Buffer.alloc(18),
            WORK_MANAGE_MAGIC_TAIL,
            Buffer.alloc(9)
        ]);

        return { service: WORK_MANAGE_SERVICE, request: request, md5sum: "*" };
    }

    start() {
        return this.workManageCommand(WORK_CONTROL.START, WORK_TYPE.AUTO_CLEAN);
    }

    stop() {
        return this.workManageCommand(WORK_CONTROL.STOP, WORK_TYPE.AUTO_CLEAN);
    }

    pause() {
        return this.workManageCommand(WORK_CONTROL.PAUSE, WORK_TYPE.AUTO_CLEAN);
    }

    resume() {
        return this.workManageCommand(WORK_CONTROL.RESUME, WORK_TYPE.AUTO_CLEAN);
    }

    home() {
        return this.workManageCommand(WORK_CONTROL.START, WORK_TYPE.RETURN);
    }

    /**
     * Manually triggers the dock to empty the dustbin ("collect dirt"). Argument-free,
     * so the 53-byte zero tail is correct. Verified on device: the station runs its
     * empty cycle while the robot stays docked.
     */
    collectDirt() {
        return this.workManageCommand(WORK_CONTROL.START, WORK_TYPE.AUTO_COLLECT_DIRT);
    }

    /**
     * @param {Array<number>} segmentIds
     */
    cleanSegments(segmentIds) {
        return this.workManageTaskStartCommand(WORK_TYPE.AREA_CLEAN, {
            cleanData: { ids: segmentIds }
        });
    }

    /**
     * Cleans one or more freeform rectangular areas via /task/WorkManage
     * (workType CUSTOM_CLEAN, "custom clean specific square"). Dots go in
     * CleanWorkData.customAreas at request byte 10 (map/Dot[], 8 bytes each), in world-frame
     * millimetres (the same frame goTo uses). Per the firmware's own message definition two
     * dots form one area, so each zone is a pair of opposite rectangle corners; the dots are
     * passed already flattened.
     *
     * `cycles` carries one pass count per area (so its length is dots.length / 2). It is
     * required: verified on device, a request with areas but an empty `cycles` is rejected
     * with "unable to find designated area", while one pass each starts the clean.
     *
     * @param {Array<{x: number, y: number}>} dots flattened pairs of opposite corners, world mm
     * @param {Array<number>} cycles pass count per area (one uint8 each)
     * @returns {{service: string, request: Buffer, md5sum: string}}
     */
    cleanZones(dots, cycles) {
        return this.workManageTaskStartCommand(WORK_TYPE.CUSTOM_CLEAN, {
            cleanData: { customAreas: dots, cycles: cycles }
        });
    }

    /**
     * @param {number} x world x in mm (SLAM frame, dock = origin)
     * @param {number} y world y in mm
     * @param {number} [theta] heading in radians
     */
    goTo(x, y, theta = 0) {
        return this.workManageCommand(WORK_CONTROL.START, WORK_TYPE.GOTO, {
            extraWorkData: {
                poses: [{ header: { frame_id: "" }, x: x, y: y, theta: theta }]
            }
        });
    }

    // ---- /map/ManipulateVirtualWall (service) ---------------------------------------

    /**
     * Read every virtual wall / no-go zone stored on a map.
     *
     * @param {number} mapId vendor map id (EcovacsX1OmniValetudoRobot.currentVendorMapId)
     * @returns {{service: string, request: Buffer, md5sum: string}}
     */
    getVirtualWalls(mapId) {
        return { service: VIRTUAL_WALL_SERVICE, request: BUILD_VWALL_REQUEST(VWALL_OP.GET, mapId, []), md5sum: "*" };
    }

    /**
     * Remove every virtual wall / no-go zone on a map.
     *
     * @param {number} mapId
     * @returns {{service: string, request: Buffer, md5sum: string}}
     */
    clearVirtualWalls(mapId) {
        return { service: VIRTUAL_WALL_SERVICE, request: BUILD_VWALL_REQUEST(VWALL_OP.CLEAR, mapId, []), md5sum: "*" };
    }

    /**
     * Add one virtual wall / no-go polygon. Dots are world-frame millimetres (the same
     * frame goTo uses). Two dots make a line wall, four a rectangular no-go zone.
     *
     * @param {number} mapId
     * @param {number} wallType EcovacsCommandFactory.VWALL_TYPE
     * @param {Array<{x: number, y: number}>} dots
     * @returns {{service: string, request: Buffer, md5sum: string}}
     */
    addVirtualWall(mapId, wallType, dots) {
        return {
            service: VIRTUAL_WALL_SERVICE,
            request: BUILD_VWALL_REQUEST(VWALL_OP.ADD, mapId, [{ vwid: 0, type: wallType, dots: dots }]),
            md5sum: "*"
        };
    }

    // ---- /setting/SettingManage (service) -------------------------------------------

    /**
     * A read-only GET request for one setting (manageType 0). The caller sends this,
     * then uses buildSettingSet() on the returned SettingData to change one field,
     * preserving every other byte (read-modify-write).
     *
     * @param {number} settingType EcovacsCommandFactory.SETTING_TYPE
     * @returns {{service: string, request: Buffer, md5sum: string}}
     */
    getSetting(settingType) {
        const request = Buffer.alloc(SETTING_REQUEST_LENGTH);
        request[SETTING_OFFSET.MANAGE_TYPE] = SETTING_MANAGE.GET;
        request[SETTING_OFFSET.SETTING_TYPE] = settingType;

        return { service: SETTING_MANAGE_SERVICE, request: request, md5sum: "*" };
    }

    /**
     * Turns a settingType plus one or more (offset, value) writes into a SET request,
     * starting from the bytes a prior GET returned so untouched settings are preserved.
     *
     * @param {number} settingType
     * @param {Buffer|null} current the SettingData bytes from a GET (its full request/response
     *                               body of SETTING_REQUEST_LENGTH), or null to start from zeros
     * @param {Array<{offset: number, value: number}>} writes
     * @returns {{service: string, request: Buffer, md5sum: string}}
     */
    buildSettingSet(settingType, current, writes) {
        const request = Buffer.alloc(SETTING_REQUEST_LENGTH);
        if (Buffer.isBuffer(current) && current.length >= SETTING_REQUEST_LENGTH) {
            current.copy(request, 0, 0, SETTING_REQUEST_LENGTH);
        }
        request[SETTING_OFFSET.MANAGE_TYPE] = SETTING_MANAGE.SET;
        request[SETTING_OFFSET.SETTING_TYPE] = settingType;
        for (const w of writes) {
            request[w.offset] = w.value;
        }

        return { service: SETTING_MANAGE_SERVICE, request: request, md5sum: "*" };
    }

    /**
     * @param {number} mode FanMode.mode 0 low, 1 high, 2 high_high
     * @param {number} [isSilent]
     * @param {Buffer|null} [current] bytes from a prior getSetting(FAN_LEVEL)
     */
    setFanLevel(mode, isSilent = 0, current = null) {
        return this.buildSettingSet(SETTING_TYPE.FAN_LEVEL, current, [
            { offset: SETTING_OFFSET.FAN_MODE, value: mode },
            { offset: SETTING_OFFSET.FAN_IS_SILENT, value: isSilent }
        ]);
    }

    /**
     * @param {number} level WaterLevel.level 0 low .. 3 ultra
     * @param {Buffer|null} [current] bytes from a prior getSetting(WATER_LEVEL)
     */
    setWaterLevel(level, current = null) {
        return this.buildSettingSet(SETTING_TYPE.WATER_LEVEL, current, [
            { offset: SETTING_OFFSET.WATER_LEVEL, value: level }
        ]);
    }

    /**
     * @param {number} type MopMode.type 0 effective, 1 performance
     * @param {Buffer|null} [current] bytes from a prior getSetting(MOP_MODE)
     */
    setMopMode(type, current = null) {
        return this.buildSettingSet(SETTING_TYPE.MOP_MODE, current, [
            { offset: SETTING_OFFSET.MOP_MODE, value: type }
        ]);
    }

    /**
     * Carpet mode is a CustomSetting: its type byte must equal CARPET_MODE and the value
     * byte carries on/off.
     *
     * @param {boolean} enabled
     * @param {Buffer|null} [current] bytes from a prior getSetting(CARPET_MODE)
     */
    setCarpetMode(enabled, current = null) {
        return this.buildSettingSet(SETTING_TYPE.CARPET_MODE, current, [
            { offset: SETTING_OFFSET.CARPET_CUSTOM_TYPE, value: SETTING_TYPE.CARPET_MODE },
            { offset: SETTING_OFFSET.CARPET_VALUE, value: enabled ? 1 : 0 }
        ]);
    }

    /**
     * Do Not Disturb (BlockTimeSetting): an on/off flag plus a start and end time. Only
     * the hour and minute of each DateTime are written; the robot's own block-time file
     * is driven from these fields (verified on device). Offsets cross-checked against the
     * firmware's settingBlock.json (end hour at offset 16, end minute at 17).
     *
     * @param {boolean} enabled
     * @param {{hour: number, minute: number}} start
     * @param {{hour: number, minute: number}} end
     * @param {Buffer|null} [current] bytes from a prior getSetting(BLOCK_TIME)
     */
    setDoNotDisturb(enabled, start, end, current = null) {
        return this.buildSettingSet(SETTING_TYPE.BLOCK_TIME, current, [
            { offset: SETTING_OFFSET.BLOCK_ON, value: enabled ? 1 : 0 },
            { offset: SETTING_OFFSET.BLOCK_START_HOUR, value: start.hour },
            { offset: SETTING_OFFSET.BLOCK_START_MIN, value: start.minute },
            { offset: SETTING_OFFSET.BLOCK_END_HOUR, value: end.hour },
            { offset: SETTING_OFFSET.BLOCK_END_MIN, value: end.minute }
        ]);
    }

    /**
     * Reads a single setting byte from the body a getSetting() call returned (response
     * layout: response@0, settingType@1, SettingData@2, same field offsets as the request).
     *
     * @param {Buffer} responseBody
     * @param {number} offset
     * @returns {number|null}
     */
    static READ_SETTING_BYTE(responseBody, offset) {
        if (!Buffer.isBuffer(responseBody) || offset >= responseBody.length) {
            return null;
        }

        return responseBody[offset];
    }

    // ---- /setting/AromatherapyLevel (publish) ---------------------------------------

    /**
     * Scent intensity is set by publishing to its topic (the robot subscribes).
     *
     * @param {number} level 0 off, 1 on, 2 low, 3 mid, 4 high, 5 ultra
     * @returns {{topic: string, type: string, payload: Buffer}}
     */
    setScent(level) {
        return {
            topic: AROMATHERAPY_TOPIC,
            type: "setting/AromatherapyLevel",
            payload: Buffer.from([level])
        };
    }

    // ---- /omni/control (publish) ----------------------------------------------------

    /**
     * Toggles the station child lock by publishing to /omni/control (type 1).
     *
     * @param {boolean} enabled
     * @returns {{topic: string, type: string, payload: Buffer}}
     */
    childLock(enabled) {
        const payload = Buffer.alloc(5);
        payload.writeUInt32LE(OMNI_CONTROL.CHILD_LOCK, 0);
        payload[4] = enabled ? 1 : 0;

        return { topic: OMNI_CONTROL_TOPIC, type: "omni/control", payload: payload };
    }

    // ---- /audio/AudioPlay (publish) -------------------------------------------------

    /**
     * @param {number} audioId EcovacsCommandFactory.AUDIO (e.g. I_AM_HERE for locate)
     * @returns {{topic: string, type: string, payload: Buffer}}
     */
    playAudio(audioId) {
        const payload = Buffer.alloc(2);
        payload.writeUInt8(AUDIO_PLAY_MODE, 0);
        payload.writeUInt8(audioId, 1);

        return { topic: AUDIO_PLAY_TOPIC, type: "audio/AudioPlay", payload: payload };
    }

    // ---- /lifespan/lifespan (service) ----------------------------------------------

    /**
     * GET/RESET/HAS for the consumable lifespan counters. X1 Pro fw 2.4.481 serves this
     * as /lifespan/lifespan (md5 28ff7c48…, from lifespan/srv/_lifespansrv.py in the fw).
     * Request is 2 bytes: [operation, part]. Response: u8 result (0 ok) + u32[] LIFE +
     * u32[] TOTAL.
     *
     * @param {number} op LIFESPAN_OP (0 GET / 1 RESET / 2 HAS)
     * @param {number} part LIFESPAN_PART (0 main brush / 1 side brush / 2 HEPA / 3 all)
     * @returns {{service: string, request: Buffer, md5sum: string}}
     */
    lifespanService(op, part) {
        return {
            service: LIFESPAN_SERVICE,
            request: Buffer.from([op, part]),
            md5sum: "*"
        };
    }

    locate() {
        return this.playAudio(AUDIO.I_AM_HERE);
    }
}

const WORK_MANAGE_SERVICE = "/task/WorkManage";
const SETTING_MANAGE_SERVICE = "/setting/SettingManage";
const VIRTUAL_WALL_SERVICE = "/map/ManipulateVirtualWall";

/** map/ManipulateVirtualWall request type */
const VWALL_OP = Object.freeze({
    ADD: 0,
    DEL: 1,
    CLEAR: 2,
    MOD: 3,
    GET: 4,
    GET_BY_ID: 5
});

/** map/VirtualWall type */
const VWALL_TYPE = Object.freeze({
    NORMAL: 0,
    CARPET: 1,
    RECOMMEND: 2
});

/**
 * Build a ManipulateVirtualWall request: uint8 type, uint32 mapid, uint32 vwid,
 * VirtualWall[] (uint32 count, then per wall: uint32 vwid, uint8 type, Dot[] = uint32
 * count + float32 x,y pairs). Verified on device.
 *
 * @param {number} op VWALL_OP
 * @param {number} mapId
 * @param {Array<{vwid: number, type: number, dots: Array<{x: number, y: number}>}>} walls
 * @returns {Buffer}
 */
function BUILD_VWALL_REQUEST(op, mapId, walls) {
    const head = Buffer.alloc(13);
    head[0] = op;
    head.writeUInt32LE(mapId >>> 0, 1);
    head.writeUInt32LE(0, 5); // top-level vwid, unused for ADD/GET/CLEAR
    head.writeUInt32LE(walls.length, 9);

    const chunks = [head];
    for (const wall of walls) {
        const wallHead = Buffer.alloc(9);
        wallHead.writeUInt32LE(wall.vwid >>> 0, 0);
        wallHead[4] = wall.type;
        wallHead.writeUInt32LE(wall.dots.length, 5);
        chunks.push(wallHead);
        for (const dot of wall.dots) {
            const dotBuf = Buffer.alloc(8);
            dotBuf.writeFloatLE(dot.x, 0);
            dotBuf.writeFloatLE(dot.y, 4);
            chunks.push(dotBuf);
        }
    }

    return Buffer.concat(chunks);
}
const AUDIO_PLAY_TOPIC = "/audio/AudioPlay";
const LIFESPAN_SERVICE = "/lifespan/lifespan";
/** @type {Readonly<{GET: number, RESET: number, HAS: number}>} */
const LIFESPAN_OP = Object.freeze({ GET: 0, RESET: 1, HAS: 2 });
/** @type {Readonly<{MAIN_BRUSH: number, SIDE_BRUSH: number, HEPA: number, ALL: number}>} */
const LIFESPAN_PART = Object.freeze({ MAIN_BRUSH: 0, SIDE_BRUSH: 1, HEPA: 2, ALL: 3 });
const SETTING_REQUEST_LENGTH = 38;
const AUDIO_PLAY_MODE = 0; // AUDIO_PLAY_PLAY_AUDIO

/** task/WorkControlType */
const WORK_CONTROL = Object.freeze({
    START: 0,
    STOP: 1,
    PAUSE: 2,
    RESUME: 3
});

/** task/WorkType (subset used for control) */
const WORK_TYPE = Object.freeze({
    AUTO_CLEAN: 0,
    AREA_CLEAN: 1,
    CUSTOM_CLEAN: 2,
    RETURN: 5,
    GOTO: 6,
    AUTO_COLLECT_DIRT: 13
});

/** setting/SettingManage manageType */
const SETTING_MANAGE = Object.freeze({
    GET: 0,
    SET: 1
});

/** setting/SettingType */
const SETTING_TYPE = Object.freeze({
    BLOCK_TIME: 4,
    MOP_MODE: 5,
    WATER_LEVEL: 6,
    FAN_LEVEL: 7,
    CARPET_MODE: 8,
    AC_ON_OFF: 13
});

/** Verified byte offsets inside the 54-byte SettingManage request */
const SETTING_OFFSET = Object.freeze({
    MANAGE_TYPE: 0,
    SETTING_TYPE: 1,
    CARPET_CUSTOM_TYPE: 2, // CustomSetting.type, must equal SETTING_TYPE.CARPET_MODE
    CARPET_VALUE: 3,       // CustomSetting.settingVal, 0 off / 1 on
    BLOCK_ON: 4,           // BlockTimeSetting.isOn, 0 off / 1 on
    BLOCK_START_HOUR: 9,   // BlockTimeSetting.startTime.hour
    BLOCK_START_MIN: 10,   // BlockTimeSetting.startTime.min
    BLOCK_END_HOUR: 16,    // BlockTimeSetting.endTime.hour
    BLOCK_END_MIN: 17,     // BlockTimeSetting.endTime.min
    MOP_MODE: 19,          // MopMode.type, 0 effective / 1 performance
    WATER_LEVEL: 20,       // verified: water "high" reads 2 (vendor HIGH) at byte 20
    FAN_MODE: 22,          // verified: fan "high" reads 1 (vendor HIGH) at byte 22
    FAN_IS_SILENT: 23,
    AC_ON_OFF: 38          // AutoCollectOnOff, 1 auto-empty on / 0 off
});

const AROMATHERAPY_TOPIC = "/setting/AromatherapyLevel";
const OMNI_CONTROL_TOPIC = "/omni/control";

/** /omni/control type field */
const OMNI_CONTROL = Object.freeze({
    CHILD_LOCK: 1,
    SLEEP_MODE: 2,
    LIGHT_ALERT: 3
});

/** audio/AudioPlay index (subset) */
const AUDIO = Object.freeze({
    I_AM_HERE: 31
});

EcovacsCommandFactory.WORK_CONTROL = WORK_CONTROL;
EcovacsCommandFactory.WORK_TYPE = WORK_TYPE;
EcovacsCommandFactory.SETTING_MANAGE = SETTING_MANAGE;
EcovacsCommandFactory.SETTING_TYPE = SETTING_TYPE;
EcovacsCommandFactory.SETTING_OFFSET = SETTING_OFFSET;
EcovacsCommandFactory.AUDIO = AUDIO;
EcovacsCommandFactory.VWALL_TYPE = VWALL_TYPE;
EcovacsCommandFactory.LIFESPAN_OP = LIFESPAN_OP;
EcovacsCommandFactory.LIFESPAN_PART = LIFESPAN_PART;

/** X1 Pro (fw 2.4.481) /task/WorkManage request definition (see class comment).
 * Encodes byte-exact to the on-device-verified commands (stop/pause/home/segment-clean
 * all exercised 2026-11-26/27). Frames are zero-padded to the 74-byte minimum by
 * workManageCommand().
 */
const WORK_MANAGE_REQUEST_TEXT = [
    "uint8 managetype",
    "uint8 workType",
    "WorkData data",
    "================================================================================",
    "MSG: task/WorkData",
    "CleanWorkData cleanData",
    "ExtraWorkData extraWorkData",
    "================================================================================",
    "MSG: task/CleanWorkData",
    "uint8[] ids",
    "map/Dot[] customAreas",
    "uint8[] cycles",
    "uint8[] states",
    "================================================================================",
    "MSG: map/Dot",
    "float32 x",
    "float32 y",
    "================================================================================",
    "MSG: task/ExtraWorkData",
    "uint8[] ids",
    "prediction/Pose[] poses",
    "RemoteMove remotes",
    "uint8[] states",
    "================================================================================",
    "MSG: prediction/Pose",
    "Header header",
    "float32 x",
    "float32 y",
    "float32 theta",
    "================================================================================",
    "MSG: std_msgs/Header",
    "uint32 seq",
    "time stamp",
    "string frame_id",
    "================================================================================",
    "MSG: task/RemoteMove",
    "uint8 RemoteMoveType",
    "uint16 lastTime",
    "int16 v",
    "int16 w"
].join("\n");

/**
 * Fixed footer bytes observed in EVERY vendor-app WorkManage request captured
 * 2026-11-28 (pause/resume/stop/return/segment-start/zone-start), always ending
 * 15 bytes before EOF. Semantics unknown (constant across frames taken minutes
 * apart); replicated verbatim for byte parity.
 */
const WORK_MANAGE_MAGIC_TAIL = Buffer.from([0x20, 0x7f, 0x00, 0x64, 0x5e, 0x7f]);

/**
 * 16-char decimal microsecond-epoch timestamp, as the vendor app embeds in every
 * WorkManage request (e.g. "1795936075019890"). ms*1000 + sub-ms jitter from
 * hrtime (Date.now()*1000 alone always ends in 000; the app's low digits vary).
 *
 * @returns {string}
 */
function BUILD_TIMESTAMP_STRING() {
    const jitter = Number(process.hrtime.bigint() % 1000n);
    return (BigInt(Date.now()) * 1000n + BigInt(jitter)).toString();
}

module.exports = EcovacsCommandFactory;
