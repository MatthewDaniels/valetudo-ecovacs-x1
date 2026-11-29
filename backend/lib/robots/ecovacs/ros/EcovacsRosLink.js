const EcovacsRosDefinitions = require("../EcovacsRosDefinitions");
const EcovacsTcpRosClient = require("./EcovacsTcpRosClient");
const Logger = require("../../../Logger");

/**
 * Feeds the X1 robot implementation from the robot's own ROS graph: subscribes to the
 * state topics and periodically fetches the map through the map service. This is the
 * reflash-free, cloud-free data path; it needs the backend to reach the ROS master
 * (127.0.0.1:11311 when running on the robot).
 *
 * The robot object needs the handle*() callbacks used below plus lastRobotState/
 * lastDockPose, which EcovacsX1OmniValetudoRobot has.
 *
 * A staleness watchdog defends against zombie subscriptions: the vendor's time daemon
 * steps the kernel clock (observed ~−20 h mid-task), after which the ROS hub stops
 * fanning out frames to pre-step TCPROS connections WITHOUT closing them — the sockets
 * stay ESTABLISHED but silent, so EcovacsTcpRosClient's close/error-driven reconnect
 * never fires and the status freezes at the boot snapshot. /robot/Robot is a 50 Hz
 * heartbeat that never legitimately goes quiet: if it yields nothing for
 * stalenessWatchdogMs (judged on the monotonic clock — the wall clock is exactly what
 * the stepper moves), every subscription is closed and re-created, which re-resolves
 * the hub port via the master. Each tick also compares wall vs monotonic progress and
 * logs CLOCK_DISCONTINUITY when something stepped the kernel clock.
 */
class EcovacsRosLink {
    /**
     * @param {object} options
     * @param {import("../EcovacsX1OmniValetudoRobot")} options.robot
     * @param {string} [options.masterUri]
     * @param {EcovacsTcpRosClient} [options.client] injected for tests
     * @param {number} [options.robotStateIntervalMs] throttle for the 50 Hz /robot/Robot topic
     * @param {number} [options.mapPollIntervalMs] 0 disables map polling
     * @param {number} [options.stalenessWatchdogMs] resubscribe when /robot/Robot has been silent this long (0 disables the watchdog; default 60000)
     * @param {number} [options.watchdogIntervalMs] watchdog tick interval (0 disables the timer, for tests; default 15000)
     * @param {number} [options.clockJumpWarnMs] wall-vs-monotonic drift per tick that logs CLOCK_DISCONTINUITY (default 5000)
     */
    constructor(options) {
        this.robot = options.robot;
        this.client = options.client ?? new EcovacsTcpRosClient({
            masterUri: options.masterUri ?? "http://127.0.0.1:11311",
            callerId: "/valetudo"
        });
        this.robotStateIntervalMs = options.robotStateIntervalMs ?? 1000;
        this.mapPollIntervalMs = options.mapPollIntervalMs ?? 30000;
        this.stalenessWatchdogMs = options.stalenessWatchdogMs ?? 60000;
        this.watchdogIntervalMs = options.watchdogIntervalMs ?? 15000;
        this.clockJumpWarnMs = options.clockJumpWarnMs ?? 5000;

        this.subscriptions = [];
        this.mapTimer = null;
        this.watchdogTimer = null;
        this.lastRobotStateAt = 0;
        this.mapPollInFlight = false;
        // monotonic ms of the last /robot/Robot connection header or frame; 0 = never connected
        this.robotStateAliveAtMs = 0;
        this.lastWatchdogWallMs = Date.now();
        this.lastWatchdogMonoMs = MONO_MS();
    }

    start() {
        this.subscribeAll();

        if (this.mapPollIntervalMs > 0) {
            this.pollMap().catch(() => { /* logged inside */ });
            this.mapTimer = setInterval(() => {
                this.pollMap().catch(() => { /* logged inside */ });
            }, this.mapPollIntervalMs);
        }

        if (this.stalenessWatchdogMs > 0) {
            // refreshed even when the timer is disarmed (watchdogIntervalMs = 0, tests), so
            // a manual first tick never compares against stamps from the far past
            this.lastWatchdogWallMs = Date.now();
            this.lastWatchdogMonoMs = MONO_MS();
            if (this.watchdogIntervalMs > 0) {
                this.watchdogTimer = setInterval(() => {
                    this.checkStaleness();
                }, this.watchdogIntervalMs);
            }
        }
    }

    /**
     * Subscribes to every state topic. Called by start() and again by the staleness
     * watchdog's resubscribe(); never arms timers.
     *
     * @private
     */
    subscribeAll() {
        const R = EcovacsRosDefinitions;
        this.subscriptions.push(
            this.client.subscribe(R.ROBOT.topic, {
                onHeader: h => {
                    this.robotStateAliveAtMs = MONO_MS(); // the publisher accepted the connection
                    this.checkMd5(R.ROBOT, h);
                },
                onMessage: body => {
                    this.robotStateAliveAtMs = MONO_MS(); // judged on the monotonic clock: the wall clock is what the vendor time-stepper moves
                    const now = Date.now();
                    if (now - this.lastRobotStateAt < this.robotStateIntervalMs) {
                        return;
                    }
                    this.lastRobotStateAt = now;
                    this.robot.handleRobotState(body);
                },
                onError: this.logError(R.ROBOT.topic)
            }),
            this.client.subscribe(R.WORK_STATE.topic, {
                onHeader: h => {
                    this.checkMd5(R.WORK_STATE, h);
                },
                onMessage: body => {
                    this.robot.handleWorkState(body);
                },
                onDisconnect: () => {
                    this.robot.handleTaskInterruption();
                },
                onError: this.logError(R.WORK_STATE.topic)
            }),
            this.client.subscribe(R.CHARGER_DOCK_INFO.topic, {
                onHeader: h => {
                    this.checkMd5(R.CHARGER_DOCK_INFO, h);
                },
                onMessage: body => {
                    this.robot.handleChargerDockInfo(body);
                },
                onError: this.logError(R.CHARGER_DOCK_INFO.topic)
            }),
            this.simpleSubscription(R.FAN_MODE, body => {
                this.robot.handleFanMode(body);
            }),
            this.simpleSubscription(R.WATER_LEVEL, body => {
                this.robot.handleWaterLevel(body);
            }),
            this.simpleSubscription(R.TASK_STATE_REPORT, body => {
                this.robot.handleTaskStateReport(body);
            }),
            this.simpleSubscription(R.TASK_RESULT, body => {
                this.robot.handleTaskResult(body);
            }),
            this.simpleSubscription(R.LIFESPAN_REPORT, body => {
                this.robot.handleLifespanReport(body);
            })
        );

        if (this.mapPollIntervalMs > 0) {
            this.pollMap().catch(() => { /* logged inside */ });
            this.mapTimer = setInterval(() => {
                this.pollMap().catch(() => { /* logged inside */ });
            }, this.mapPollIntervalMs);
        }
    }

    stop() {
        if (this.watchdogTimer !== null) {
            clearInterval(this.watchdogTimer);
            this.watchdogTimer = null;
        }
        clearInterval(this.mapTimer);
        this.mapTimer = null;
        this.subscriptions.forEach(s => {
            s.close();
        });
        this.subscriptions = [];
    }

    /**
     * @param {string} service
     * @param {Buffer} request
     * @param {string} [md5sum]
     * @returns {Promise<Buffer>} the response body
     */
    callService(service, request, md5sum) {
        return this.client.callService(service, request, {
            md5sum: md5sum ?? "*",
            timeoutMs: 15000
        });
    }

    /**
     * @param {string} topic
     * @param {string} type
     * @param {Buffer} payload
     * @returns {Promise<void>}
     */
    async publish(topic, type, payload) {
        await this.client.publish(topic, type, payload, {});
    }

    /**
     * Fetches the current map (type 0, mapid 0) and hands it to the robot together
     * with the latest robot and charger poses.
     *
     * @returns {Promise<void>}
     */
    async pollMap() {
        if (this.mapPollInFlight) {
            return;
        }
        this.mapPollInFlight = true;
        try {
            const payload = await this.client.callService(MAP_SERVICE, MAP_REQUEST, { md5sum: "*", timeoutMs: 20000 });
            await this.robot.handleMapData(payload, {
                robot: this.robot.lastRobotState ? this.robot.lastRobotState.pose : undefined,
                charger: this.robot.lastDockPose
            });
        } catch (err) {
            Logger.warn(`ROS map poll failed: ${err.message}`);
        } finally {
            this.mapPollInFlight = false;
        }
    }

    /**
     * @private
     * @param {{topic: string, md5sum: string}} def
     * @param {(body: Buffer) => void} onMessage
     */
    simpleSubscription(def, onMessage) {
        return this.client.subscribe(def.topic, {
            onHeader: h => {
                this.checkMd5(def, h);
            },
            onMessage: onMessage,
            onError: this.logError(def.topic)
        });
    }

    /**
     * @private
     * @param {{topic: string, md5sum: string}} def
     * @param {Object<string, string>} header
     */
    checkMd5(def, header) {
        if (header.md5sum && header.md5sum !== def.md5sum) {
            Logger.warn(`ROS ${def.topic} md5 ${header.md5sum} differs from the embedded definition (${def.md5sum}); the firmware may have changed the message layout`);
        } else {
            Logger.info(`ROS ${def.topic} subscribed (${header.type ?? "?"})`);
        }
    }

    /**
     * @private
     * @param {string} topic
     * @returns {(err: Error) => void}
     */
    logError(topic) {
        return err => {
            Logger.warn(`ROS ${topic}: ${err.message}`);
        };
    }

    /**
     * One watchdog tick: logs kernel-clock steps (wall clock moving without the
     * monotonic clock) and re-subscribes when /robot/Robot has been silent for longer
     * than stalenessWatchdogMs. Staleness is only judged once the topic has delivered
     * at least a connection header — a graph that never came up is the TCPROS client's
     * reconnect-backoff territory, not a zombie subscription.
     *
     * @private
     */
    checkStaleness() {
        const nowMono = MONO_MS();
        const nowWall = Date.now();
        const wallDelta = nowWall - this.lastWatchdogWallMs;
        const monoDelta = nowMono - this.lastWatchdogMonoMs;
        this.lastWatchdogWallMs = nowWall;
        this.lastWatchdogMonoMs = nowMono;

        if (Math.abs(wallDelta - monoDelta) > this.clockJumpWarnMs) {
            Logger.warn(`CLOCK_DISCONTINUITY: wall clock moved ${wallDelta} ms while the monotonic clock moved ${monoDelta} ms since the last watchdog tick (${wallDelta - monoDelta} ms delta) — something stepped the kernel clock (vendor time daemon?)`);
        }

        if (this.stalenessWatchdogMs > 0 && this.robotStateAliveAtMs > 0 && nowMono - this.robotStateAliveAtMs > this.stalenessWatchdogMs) {
            this.resubscribe(nowMono - this.robotStateAliveAtMs);
        }
    }

    /**
     * Closes and re-creates all subscriptions. A healthy /robot/Robot never goes quiet,
     * so silence while the connection still shows ESTABLISHED means the hub is starving
     * this TCPROS connection (observed after the vendor time daemon steps the kernel
     * clock mid-task) and no close/error will ever arrive to trigger the client's own
     * reconnect. Fresh connections work fine, so re-subscribing recovers — and each new
     * requestTopic re-resolves the hub's current port.
     *
     * @private
     * @param {number} silentMs how long /robot/Robot had been silent
     */
    resubscribe(silentMs) {
        Logger.warn(`ROS ${EcovacsRosDefinitions.ROBOT.topic} silent for ${silentMs >= 1000 ? `${Math.round(silentMs / 1000)} s` : `${Math.round(silentMs)} ms`} while the connection appeared established — zombie subscription suspected; closing and re-subscribing all topics`);
        this.subscriptions.forEach(s => {
            try {
                s.close();
            } catch {
                // already gone; the fresh subscription replaces it regardless
            }
        });
        this.subscriptions = [];
        this.robotStateAliveAtMs = MONO_MS(); // judge the fresh subscriptions from now on; onHeader/onMessage refresh this once frames flow again
        this.subscribeAll();
    }
}

const MAP_SERVICE = "/map/GetCurrentCompressMap";
// map/GetCurrentCompressMapRequest: uint8 type (0 = current), uint32 mapid (0 = current)
const MAP_REQUEST = Buffer.from([0, 0, 0, 0, 0]);

/**
 * Monotonic milliseconds (CLOCK_MONOTONIC via hrtime). Immune to the kernel wall clock
 * being stepped by the vendor time daemon — which is exactly when staleness is judged;
 * wall-clock arithmetic would go negative after a step and mask the zombie for the size
 * of the step (hours).
 *
 * @returns {number}
 */
function MONO_MS() {
    return Number(process.hrtime.bigint() / 1000000n);
}

module.exports = EcovacsRosLink;
