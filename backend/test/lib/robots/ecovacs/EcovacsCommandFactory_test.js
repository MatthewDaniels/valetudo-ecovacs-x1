const assert = require("node:assert");
const { describe, it } = require("node:test");

const EcovacsCommandFactory = require("../../../../lib/robots/ecovacs/EcovacsCommandFactory");

const hex = buf => {
    return Buffer.from(buf).toString("hex");
};

// X1 Pro (zj2102-x3-t10, fw 2.4.481) wire layout, from the fw's own ROS python
// service definitions (task/srv/_WorkManage.py). Variable-length arrays are
// u32-length-prefixed; WorkData empty = 35 bytes → 37-byte empty request.
describe("EcovacsCommandFactory", () => {
    const factory = new EcovacsCommandFactory();

    describe("WorkManage commands (byte-exact, X1 Pro fw 2.4.481 layout)", () => {
        it("home = managetype 0, workType 5, 37 bytes", () => {
            const c = factory.home();

            assert.strictEqual(c.service, "/task/WorkManage");
            assert.strictEqual(c.md5sum, "*");
            assert.strictEqual(c.request.length, 74);
            assert.strictEqual(c.request[0], 0);
            assert.strictEqual(c.request[1], 5);
            // all WorkData counts/fields zero
            assert.strictEqual(hex(c.request), "0005" + "00".repeat(72));
        });

        it("collectDirt = managetype 0, workType 13, 37 bytes", () => {
            const c = factory.collectDirt();

            assert.strictEqual(c.service, "/task/WorkManage");
            assert.strictEqual(c.md5sum, "*");
            assert.strictEqual(c.request.length, 74);
            assert.strictEqual(c.request[0], 0);
            assert.strictEqual(c.request[1], 13);
            assert.strictEqual(hex(c.request), "000d" + "00".repeat(72));
        });

        it("start = managetype 0, workType 0", () => {
            const c = factory.start();
            assert.strictEqual(hex(c.request), "0000" + "00".repeat(72));
        });

        it("stop / pause / resume set the manage type", () => {
            assert.strictEqual(factory.stop().request[0], 1);
            assert.strictEqual(factory.pause().request[0], 2);
            assert.strictEqual(factory.resume().request[0], 3);
            assert.strictEqual(factory.stop().request.length, 74);
        });

        it("cleanSegments puts the id count at byte 2 and ids from byte 6", () => {
            const c = factory.cleanSegments([2]);

            assert.strictEqual(c.request.length, 75);
            assert.strictEqual(c.request[0], 0);
            assert.strictEqual(c.request[1], 1); // AREA_CLEAN
            assert.strictEqual(c.request.readUInt32LE(2), 1); // ids count
            assert.strictEqual(c.request[6], 2); // first id

            const multi = factory.cleanSegments([3, 4, 5]);
            assert.strictEqual(multi.request.length, 77);
            assert.strictEqual(multi.request.readUInt32LE(2), 3);
            assert.deepStrictEqual([...multi.request.subarray(6, 9)], [3, 4, 5]);
        });

        it("goTo puts the pose count at byte 22 and x,y,theta at 42,46,50", () => {
            const c = factory.goTo(812, 135, -2.571);

            assert.strictEqual(c.request.length, 102);
            assert.strictEqual(c.request[0], 0);
            assert.strictEqual(c.request[1], 6); // GOTO
            assert.strictEqual(c.request.readUInt32LE(22), 1); // poses count
            // pose: header seq@26, stamp@30-37, frame_id len@38 (0), x@42, y@46, theta@50
            assert.strictEqual(c.request.readUInt32LE(26), 0); // seq
            assert.strictEqual(c.request.readUInt32LE(38), 0); // empty frame_id
            assert.strictEqual(Math.round(c.request.readFloatLE(42)), 812);
            assert.strictEqual(Math.round(c.request.readFloatLE(46)), 135);
            assert.ok(Math.abs(c.request.readFloatLE(50) + 2.571) < 1e-3);
        });

        it("cleanZones puts customAreas at byte 6, dots at 10, and the cycle count after", () => {
            const c = factory.cleanZones([
                { x: 500, y: 1500 },
                { x: -500, y: -1500 }
            ], [1]);

            assert.strictEqual(c.service, "/task/WorkManage");
            assert.strictEqual(c.md5sum, "*");
            assert.strictEqual(c.request.length, 91);
            assert.strictEqual(c.request[0], 0);
            assert.strictEqual(c.request[1], 2); // CUSTOM_CLEAN
            assert.strictEqual(c.request.readUInt32LE(6), 2); // customAreas count
            assert.strictEqual(c.request.readFloatLE(10), 500);
            assert.strictEqual(c.request.readFloatLE(14), 1500);
            assert.strictEqual(c.request.readFloatLE(18), -500);
            assert.strictEqual(c.request.readFloatLE(22), -1500);
            assert.strictEqual(c.request.readUInt32LE(26), 1); // cycles count (one area)
            assert.strictEqual(c.request[30], 1); // one pass
            // ids count (byte 2) stays zero
            assert.strictEqual(c.request.readUInt32LE(2), 0);
        });
    });

    describe("SettingManage commands", () => {
        it("getSetting is a 38-byte GET for the type", () => {
            const c = factory.getSetting(EcovacsCommandFactory.SETTING_TYPE.FAN_LEVEL);

            assert.strictEqual(c.service, "/setting/SettingManage");
            assert.strictEqual(c.request.length, 38);
            assert.strictEqual(c.request[0], 0); // GET
            assert.strictEqual(c.request[1], 7); // FAN_LEVEL
        });

        it("setFanLevel writes mode at byte 22 and isSilent at 23, as a SET", () => {
            const c = factory.setFanLevel(2, 0);

            assert.strictEqual(c.request[0], 1); // SET
            assert.strictEqual(c.request[1], 7); // FAN_LEVEL
            assert.strictEqual(c.request[22], 2);
            assert.strictEqual(c.request[23], 0);
        });

        it("setWaterLevel writes level at byte 20", () => {
            const c = factory.setWaterLevel(3);

            assert.strictEqual(c.request[0], 1);
            assert.strictEqual(c.request[1], 6); // WATER_LEVEL
            assert.strictEqual(c.request[20], 3);
        });

        it("read-modify-write preserves other bytes from a prior GET", () => {
            const current = Buffer.alloc(38);
            current[20] = 2; // some existing water level in the fetched SettingData
            current[30] = 9; // some unrelated byte we must not clobber
            const c = factory.setFanLevel(1, 0, current);

            assert.strictEqual(c.request[22], 1); // our write
            assert.strictEqual(c.request[30], 9); // preserved
        });
    });

    describe("mop / carpet / scent (verified offsets)", () => {
        it("setMopMode writes MopMode.type at byte 19", () => {
            const c = factory.setMopMode(1);

            assert.strictEqual(c.request[0], 1); // SET
            assert.strictEqual(c.request[1], 5); // MOP_MODE
            assert.strictEqual(c.request[19], 1);
        });

        it("setCarpetMode writes the CustomSetting type at byte 2 and on/off at byte 3", () => {
            const on = factory.setCarpetMode(true);
            assert.strictEqual(on.request[1], 8); // CARPET_MODE settingType
            assert.strictEqual(on.request[2], 8); // CustomSetting.type must equal CARPET_MODE
            assert.strictEqual(on.request[3], 1);

            assert.strictEqual(factory.setCarpetMode(false).request[3], 0);
        });

        it("setScent publishes a 1-byte level to the aromatherapy topic", () => {
            const c = factory.setScent(4);

            assert.strictEqual(c.topic, "/setting/AromatherapyLevel");
            assert.strictEqual(c.payload.length, 1);
            assert.strictEqual(c.payload[0], 4);
        });

        it("READ_SETTING_BYTE reads a byte from a GET response body", () => {
            const body = Buffer.alloc(38);
            body[3] = 1;
            assert.strictEqual(EcovacsCommandFactory.READ_SETTING_BYTE(body, 3), 1);
            assert.strictEqual(EcovacsCommandFactory.READ_SETTING_BYTE(body, 99), null);
            assert.strictEqual(EcovacsCommandFactory.READ_SETTING_BYTE("x", 0), null);
        });
    });

    describe("audio / locate", () => {
        it("locate publishes audio/AudioPlay with audiomode 0, value 31 (2 bytes, X1 Pro msg)", () => {
            const c = factory.locate();

            assert.strictEqual(c.topic, "/audio/AudioPlay");
            assert.strictEqual(c.type, "audio/AudioPlay");
            assert.strictEqual(c.payload.length, 2);
            assert.strictEqual(c.payload[0], 0);
            assert.strictEqual(c.payload[1], 31);
            assert.strictEqual(hex(c.payload), "001f");
        });
    });

    describe("ManipulateVirtualWall commands (byte-exact, verified on device)", () => {
        it("getVirtualWalls = type 4, mapid, zero vwid and wall count (13 bytes)", () => {
            const c = factory.getVirtualWalls(0x414a57ed);

            assert.strictEqual(c.service, "/map/ManipulateVirtualWall");
            assert.strictEqual(c.md5sum, "*");
            assert.strictEqual(c.request.length, 13);
            assert.strictEqual(c.request[0], 4);
            assert.strictEqual(c.request.readUInt32LE(1), 0x414a57ed);
            assert.strictEqual(c.request.readUInt32LE(9), 0); // wall count
        });

        it("clearVirtualWalls = type 2", () => {
            const c = factory.clearVirtualWalls(0x414a57ed);

            assert.strictEqual(c.request[0], 2);
            assert.strictEqual(c.request.length, 13);
        });

        it("addVirtualWall encodes one wall with its dots as float32 mm", () => {
            const c = factory.addVirtualWall(0x414a57ed, EcovacsCommandFactory.VWALL_TYPE.NORMAL, [
                { x: 500, y: 500 },
                { x: 500, y: 1500 }
            ]);

            assert.strictEqual(c.request[0], 0); // ADD
            assert.strictEqual(c.request.readUInt32LE(9), 1); // one wall
            // wall header at offset 13: vwid(4), type(1), dotCount(4)
            assert.strictEqual(c.request.readUInt32LE(13), 0); // vwid
            assert.strictEqual(c.request[17], 0); // type NORMAL
            assert.strictEqual(c.request.readUInt32LE(18), 2); // two dots
            assert.strictEqual(c.request.readFloatLE(22), 500);
            assert.strictEqual(c.request.readFloatLE(26), 500);
            assert.strictEqual(c.request.readFloatLE(30), 500);
            assert.strictEqual(c.request.readFloatLE(34), 1500);
            assert.strictEqual(c.request.length, 38);
        });
    });
});
