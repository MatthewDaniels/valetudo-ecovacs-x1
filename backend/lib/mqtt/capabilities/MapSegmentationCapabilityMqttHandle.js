const CapabilityMqttHandle = require("./CapabilityMqttHandle");
const DataType = require("../homie/DataType");
const HassAnchor = require("../homeassistant/HassAnchor");
const Logger = require("../../Logger");
const PropertyMqttHandle = require("../handles/PropertyMqttHandle");

class MapSegmentationCapabilityMqttHandle extends CapabilityMqttHandle {
    /**
     * @param {object} options
     * @param {import("../handles/RobotMqttHandle")} options.parent
     * @param {import("../MqttController")} options.controller MqttController instance
     * @param {import("../../core/ValetudoRobot")} options.robot
     * @param {import("../../core/capabilities/MapSegmentationCapability")} options.capability
     */
    constructor(options) {
        super(Object.assign(options, {
            friendlyName: "Segment cleaning"
        }));
        this.capability = options.capability;

        this.registerChild(new PropertyMqttHandle({
            parent: this,
            controller: this.controller,
            topicName: "clean",
            friendlyName: "Clean segments",
            datatype: DataType.STRING,
            format: "same json as the REST interface",
            setter: async (value) => {
                const reqSegments = JSON.parse(value);

                if (Array.isArray(reqSegments.segment_ids) && reqSegments.segment_ids.length > 0) {
                    const requestOptions = {};

                    if (typeof reqSegments.iterations === "number") {
                        requestOptions.iterations = reqSegments.iterations;
                    }

                    if (reqSegments.customOrder === true) {
                        requestOptions.customOrder = true;
                    }

                    // X1 Pro (fw 2.4.481): the WorkManage area ids (the SpotArealist
                    // areaids in the robot's map files) are a DIFFERENT id space than the
                    // map's display segment ids, and the vendor resolves them
                    // authoritatively. Pass the requested ids through untouched — the
                    // vendor replies "Could not find the requested area" for unknown ids,
                    // which surfaces as a clean task error instead of a hard failure here.
                    const segments = reqSegments.segment_ids.map(id => {
                        return { id: `${id}` };
                    });

                    await this.capability.executeSegmentAction(segments, requestOptions);
                } else {
                    throw new Error("Missing or empty segment_ids Array in payload");
                }
            },
            helpText: "This handle accepts a JSON object identical to the one used by the REST API.\n\n" +
                "Simply use the Map in the Valetudo UI, select the desired segments and iterations and then long-press the button that would start the action.<br/>\n" +
                "This will open a modal containing the copy-pasteable payload.\n\n" +
                "\n**Note:** Not all firmwares support customOrder.\n\n" +
                "Sample payload:\n\n" +
                "```json\n" +
                JSON.stringify({
                    segment_ids: [
                        "20",
                        "18",
                        "16"
                    ],
                    iterations: 2,
                    customOrder: true
                }, null, 2) +
                "\n```"
        }).also((prop) => {
            this.controller.hassAnchorProvider.getTopicReference(
                HassAnchor.REFERENCE.CLEAN_SEGMENT_COMMAND
            ).post(prop.getBaseTopic() + "/set").catch(err => {
                Logger.error("Error while posting value to HassAnchor", err);
            });
        }));
    }
}

MapSegmentationCapabilityMqttHandle.OPTIONAL = false;

module.exports = MapSegmentationCapabilityMqttHandle;
