const ConsumableMonitoringCapability = require("../../../core/capabilities/ConsumableMonitoringCapability");
const ValetudoConsumable = require("../../../entities/core/ValetudoConsumable");
const EcovacsCommandFactory = require("../EcovacsCommandFactory");

const TYPE = ValetudoConsumable.TYPE;
const SUB_TYPE = ValetudoConsumable.SUB_TYPE;
const PERCENT = ValetudoConsumable.UNITS.PERCENT;

// Maps each Valetudo consumable to its field in the robot's lifespan report.
const CONSUMABLES = Object.freeze([
    { type: TYPE.BRUSH, subType: SUB_TYPE.MAIN, field: "mainBrush", part: EcovacsCommandFactory.LIFESPAN_PART.MAIN_BRUSH },
    { type: TYPE.BRUSH, subType: SUB_TYPE.SIDE_RIGHT, field: "sideBrush", part: EcovacsCommandFactory.LIFESPAN_PART.SIDE_BRUSH },
    { type: TYPE.FILTER, subType: SUB_TYPE.MAIN, field: "filter", part: EcovacsCommandFactory.LIFESPAN_PART.HEPA },
    { type: TYPE.MOP, subType: SUB_TYPE.MAIN, field: "mop", part: null } // vendor lifespan service has no mop part
]);

/**
 * Reports consumable remaining-life percentages from the robot's /lifespan/lifespanreport
 * topic (stored by EcovacsX1OmniValetudoRobot.handleLifespanReport). Reset is not yet mapped
 * on the local interface.
 *
 * @extends ConsumableMonitoringCapability<import("../EcovacsX1OmniValetudoRobot")>
 */
class EcovacsConsumableMonitoringCapability extends ConsumableMonitoringCapability {
    /**
     * @returns {Promise<Array<ValetudoConsumable>>}
     */
    async getConsumables() {
        const report = this.robot.lastLifespanReport ?? null;

        const consumables = [];
        for (const c of CONSUMABLES) {
            let value = report && typeof report[c.field] === "number" ? report[c.field] : null;

            // The /lifespan/lifespan service serves fresh counters on demand — prefer it
            // over the (change-only) lifespan report, which is empty until a clean runs.
            if (c.part !== null) {
                try {
                    value = (await this.robot.getLifespan(c.part)).percent;
                } catch (e) {
                    // fall back to the last report value; if that is also missing the
                    // consumable is omitted entirely rather than shown with a made-up value
                }
            }

            if (value === null) {
                continue;
            }

            consumables.push(new ValetudoConsumable({
                type: c.type,
                subType: c.subType,
                remaining: {
                    value: value,
                    unit: PERCENT
                }
            }));
        }

        this.raiseEventIfRequired(consumables);

        return consumables;
    }

    /**
     * @param {string} type
     * @param {string} [subType]
     * @returns {Promise<void>}
     */
    async resetConsumable(type, subType) {
        const entry = CONSUMABLES.find(c => c.type === type && (subType === undefined || c.subType === subType));

        if (!entry || entry.part === null) {
            throw new Error("Consumable reset is not supported by the vendor lifespan service");
        }

        await this.robot.resetLifespan(entry.part);
    }

    getProperties() {
        return {
            availableConsumables: CONSUMABLES.map(c => {
                return {
                    type: c.type,
                    subType: c.subType,
                    unit: PERCENT,
                    maxValue: 100
                };
            })
        };
    }
}

module.exports = EcovacsConsumableMonitoringCapability;
