const assert = require("node:assert");
const { describe, it } = require("node:test");

const EcovacsRosLink = require("../../../../../lib/robots/ecovacs/ros/EcovacsRosLink");

function fakeGraph() {
    const subs = {};
    const subsByTopic = {};
    const calls = [];
    const client = {
        subscribe: (topic, handlers) => {
            const record = { handlers: handlers, closed: false };
            (subsByTopic[topic] = subsByTopic[topic] ?? []).push(record);
            subs[topic] = record; // latest subscription wins; subsByTopic keeps the full history
            return {
                close: () => {
                    record.closed = true;
                }
            };
        },
        callService: async (service, request, options) => {
            calls.push({ service: service, request: request, options: options });
            return Buffer.from("map-bytes");
        }
    };
    return { subs: subs, subsByTopic: subsByTopic, calls: calls, client: client };
}

function fakeRobot() {
    const robot = {
        robotStates: [], workStates: [], dockInfos: [], maps: [],
        lastRobotState: null, lastDockPose: null,
        handleRobotState: b => {
            robot.robotStates.push(b);
            robot.lastRobotState = { pose: { x: 1, y: 2, theta: 3 } };
        },
        handleWorkState: b => {
            robot.workStates.push(b);
        },
        handleChargerDockInfo: b => {
            robot.dockInfos.push(b);
            robot.lastDockPose = { x: 4, y: 5, theta: 6 };
        },
        handleMapData: async (payload, poses) => {
            robot.maps.push({ payload: payload, poses: poses });
        },
        fanModes: [], waterLevels: [], taskStateReports: [], taskResults: [], lifespanReports: [],
        handleFanMode: b => {
            robot.fanModes.push(b);
        },
        handleWaterLevel: b => {
            robot.waterLevels.push(b);
        },
        handleTaskStateReport: b => {
            robot.taskStateReports.push(b);
        },
        handleTaskResult: b => {
            robot.taskResults.push(b);
        },
        handleLifespanReport: b => {
            robot.lifespanReports.push(b);
        }
    };
    return robot;
}

describe("EcovacsRosLink", () => {
    it("subscribes to the state topics and routes messages", () => {
        const graph = fakeGraph();
        const robot = fakeRobot();
        const link = new EcovacsRosLink({ robot: robot, client: graph.client, mapPollIntervalMs: 0, robotStateIntervalMs: 0 });
        link.start();

        assert.deepStrictEqual(Object.keys(graph.subs).sort(), [
            "/lifespan/lifespanreport", "/map/ChargerDockInfo", "/robot/Robot", "/setting/FanMode", "/setting/WaterLevel",
            "/task/TaskResult", "/task/TaskStateReport", "/task/WorkState"
        ]);
        graph.subs["/robot/Robot"].handlers.onMessage(Buffer.from("r"));
        graph.subs["/task/WorkState"].handlers.onMessage(Buffer.from("w"));
        graph.subs["/map/ChargerDockInfo"].handlers.onMessage(Buffer.from("d"));
        graph.subs["/setting/FanMode"].handlers.onMessage(Buffer.from("f"));
        graph.subs["/setting/WaterLevel"].handlers.onMessage(Buffer.from("l"));
        graph.subs["/task/TaskStateReport"].handlers.onMessage(Buffer.from("s"));
        graph.subs["/task/TaskResult"].handlers.onMessage(Buffer.from("t"));
        graph.subs["/lifespan/lifespanreport"].handlers.onMessage(Buffer.from("c"));

        assert.strictEqual(robot.robotStates.length, 1);
        assert.strictEqual(robot.workStates.length, 1);
        assert.strictEqual(robot.dockInfos.length, 1);
        assert.strictEqual(robot.fanModes.length, 1);
        assert.strictEqual(robot.waterLevels.length, 1);
        assert.strictEqual(robot.taskStateReports.length, 1);
        assert.strictEqual(robot.taskResults.length, 1);
        assert.strictEqual(robot.lifespanReports.length, 1);

        link.stop();
        assert.ok(Object.values(graph.subs).every(s => {
            return s.closed;
        }));
    });

    it("throttles the 50 Hz robot state topic", () => {
        const graph = fakeGraph();
        const robot = fakeRobot();
        const link = new EcovacsRosLink({ robot: robot, client: graph.client, mapPollIntervalMs: 0, robotStateIntervalMs: 1000 });
        link.start();
        for (let i = 0; i < 50; i++) {
            graph.subs["/robot/Robot"].handlers.onMessage(Buffer.from("r"));
        }
        link.stop();

        assert.strictEqual(robot.robotStates.length, 1);
    });

    it("polls the map service and passes the latest poses", async () => {
        const graph = fakeGraph();
        const robot = fakeRobot();
        const link = new EcovacsRosLink({ robot: robot, client: graph.client, mapPollIntervalMs: 0, robotStateIntervalMs: 0 });
        link.start();
        graph.subs["/robot/Robot"].handlers.onMessage(Buffer.from("r"));
        graph.subs["/map/ChargerDockInfo"].handlers.onMessage(Buffer.from("d"));
        await link.pollMap();
        link.stop();

        assert.strictEqual(graph.calls.length, 1);
        assert.strictEqual(graph.calls[0].service, "/map/GetCurrentCompressMap");
        assert.deepStrictEqual([...graph.calls[0].request], [0, 0, 0, 0, 0]);
        assert.strictEqual(robot.maps.length, 1);
        assert.strictEqual(robot.maps[0].payload.toString(), "map-bytes");
        assert.deepStrictEqual(robot.maps[0].poses, { robot: { x: 1, y: 2, theta: 3 }, charger: { x: 4, y: 5, theta: 6 } });
    });

    it("survives a failing map service", async () => {
        const graph = fakeGraph();
        graph.client.callService = async () => {
            throw new Error("no such service");
        };
        const robot = fakeRobot();
        const link = new EcovacsRosLink({ robot: robot, client: graph.client, mapPollIntervalMs: 0 });
        link.start();
        await link.pollMap();
        link.stop();

        assert.strictEqual(robot.maps.length, 0);
    });

    it("resubscribes every topic when /robot/Robot goes silent", () => {
        const graph = fakeGraph();
        const robot = fakeRobot();
        const link = new EcovacsRosLink({ robot: robot, client: graph.client, mapPollIntervalMs: 0, robotStateIntervalMs: 0, stalenessWatchdogMs: 60000, watchdogIntervalMs: 0 });
        link.start();
        graph.subs["/robot/Robot"].handlers.onMessage(Buffer.from("r"));

        // simulate silence past the threshold without real time passing
        link.robotStateAliveAtMs -= 60000 + 1;
        link.checkStaleness();

        for (const records of Object.values(graph.subsByTopic)) {
            assert.strictEqual(records.length, 2);
            assert.ok(records[0].closed, "stale subscription should be closed");
            assert.ok(!records[1].closed, "fresh subscription should be open");
        }
        // the robot state handler still works through the fresh subscription
        graph.subs["/robot/Robot"].handlers.onMessage(Buffer.from("r2"));
        assert.strictEqual(robot.robotStates.length, 2);

        link.stop();
    });

    it("does not resubscribe while /robot/Robot keeps delivering", () => {
        const graph = fakeGraph();
        const robot = fakeRobot();
        const link = new EcovacsRosLink({ robot: robot, client: graph.client, mapPollIntervalMs: 0, robotStateIntervalMs: 0, stalenessWatchdogMs: 60000, watchdogIntervalMs: 0 });
        link.start();
        graph.subs["/robot/Robot"].handlers.onMessage(Buffer.from("r"));
        link.checkStaleness(); // fresh frame moments ago
        graph.subs["/robot/Robot"].handlers.onMessage(Buffer.from("r"));
        link.checkStaleness();

        for (const records of Object.values(graph.subsByTopic)) {
            assert.strictEqual(records.length, 1);
            assert.ok(!records[0].closed);
        }

        link.stop();
    });

    it("does not resubscribe before /robot/Robot ever connected (backoff territory)", () => {
        const graph = fakeGraph();
        const robot = fakeRobot();
        const link = new EcovacsRosLink({ robot: robot, client: graph.client, mapPollIntervalMs: 0, stalenessWatchdogMs: 60000, watchdogIntervalMs: 0 });
        link.start();
        link.robotStateAliveAtMs = 0; // no header, no frame, ever
        link.checkStaleness();

        for (const records of Object.values(graph.subsByTopic)) {
            assert.strictEqual(records.length, 1);
        }

        link.stop();
    });

    it("resubscribes from the armed timer when frames stop", async () => {
        const graph = fakeGraph();
        const robot = fakeRobot();
        const link = new EcovacsRosLink({ robot: robot, client: graph.client, mapPollIntervalMs: 0, robotStateIntervalMs: 0, stalenessWatchdogMs: 60, watchdogIntervalMs: 20 });
        link.start();
        graph.subs["/robot/Robot"].handlers.onMessage(Buffer.from("r"));
        await new Promise(resolve => setTimeout(resolve, 200));
        link.stop();

        for (const records of Object.values(graph.subsByTopic)) {
            // the fresh subscription may itself have been resubscribed by a later tick
            // (it never delivers frames in this test), so only assert a resubscribe happened
            assert.ok(records.length >= 2, `expected at least 2 subscription generations, got ${records.length}`);
            assert.ok(records[0].closed);
        }
    });

    it("logs CLOCK_DISCONTINUITY when the wall clock jumps", () => {
        const Logger = require("../../../../../lib/Logger");
        const warns = [];
        const origWarn = Logger.warn;
        Logger.warn = (...args) => {
            warns.push(args.join(" "));
        };
        let link;
        try {
            const graph = fakeGraph();
            const robot = fakeRobot();
            link = new EcovacsRosLink({ robot: robot, client: graph.client, mapPollIntervalMs: 0, stalenessWatchdogMs: 60000, watchdogIntervalMs: 0 });
            link.start(); // arms the wall/monotonic stamps
            link.lastWatchdogWallMs -= 20 * 3600 * 1000; // simulate the vendor daemon stepping the wall clock −20 h since the armed stamp
            link.checkStaleness();

            assert.ok(warns.some(w => w.includes("CLOCK_DISCONTINUITY")), `expected a CLOCK_DISCONTINUITY warning, got: ${JSON.stringify(warns)}`);
        } finally {
            Logger.warn = origWarn;
            if (link) {
                link.stop();
            }
        }
    });
});
