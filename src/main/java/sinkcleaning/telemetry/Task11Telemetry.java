package sinkcleaning.telemetry;

import com.google.gson.*;
import com.kuka.roboticsAPI.controllerModel.sunrise.SunriseController;
import com.kuka.roboticsAPI.deviceModel.*;
import com.kuka.roboticsAPI.geometricModel.*;
import com.kuka.roboticsAPI.sensorModel.*;
import java.util.concurrent.Callable;
import static sinkcleaning.telemetry.OptionalReadings.numbers;

/** Read-only Sunrise channels. Every SDK invocation runs inside the optional worker. */
public final class Task11Telemetry {
    private TorqueSensorData measured, external;
    private ForceSensorData wrench;

    public Task11Telemetry(OptionalReadings out, LBR robot, Tool tool) {
        // Fast readings retain the original Task 11 field names and units.
        out.add("tcp", 15, () -> pose(robot.getCurrentCartesianPosition(tool.getDefaultMotionFrame())));
        out.add("torque", 15, () -> {
            measured = robot.getMeasuredTorque(); return joints(measured.getTorqueValues());
        });
        out.add("extTorque", 15, () -> {
            external = robot.getExternalTorque(); return joints(external.getTorqueValues());
        });
        // Preserve the old getter's convention, but do not label it as a verified TCP frame.
        out.add("extForce", 15, () -> wrench(robot.getSensorForExternalForce().getSensorData()));
        out.add("tcpWrenchBase", 15, () -> {
            wrench = robot.getExternalForceTorque(tool.getDefaultMotionFrame(), robot.getRootFrame());
            return wrench(wrench);
        });
        out.add("measuredTorqueTimestampNs", 100, () -> new JsonPrimitive(measured.getTimestamp()));
        out.add("externalTorqueTimestampNs", 100, () -> new JsonPrimitive(external.getTimestamp()));
        out.add("wrenchTimestampNs", 100, () -> new JsonPrimitive(wrench.getTimestamp()));
        out.add("wrenchInaccuracy", 100, () -> numbers(
                wrench.getTorqueInaccuracy().getX(), wrench.getTorqueInaccuracy().getY(), wrench.getTorqueInaccuracy().getZ(),
                wrench.getForceInaccuracy().getX(), wrench.getForceInaccuracy().getY(), wrench.getForceInaccuracy().getZ()));
        out.add("commandedJoints", 100, () -> joints(robot.getCommandedJointPosition().get()));
        out.add("commandedTcpBase", 100, () -> pose(robot.getCommandedCartesianPosition(
                tool.getDefaultMotionFrame(), robot.getRootFrame())));
        out.add("flangeBase", 100, () -> pose(robot.getCurrentCartesianPosition(robot.getFlange(), robot.getRootFrame())));
        out.add("tcpBase", 100, () -> pose(robot.getCurrentCartesianPosition(tool.getDefaultMotionFrame(), robot.getRootFrame())));
        out.add("redundancy", 100, () -> {
            Frame frame = robot.getCurrentCartesianPosition(tool.getDefaultMotionFrame());
            LBRE1Redundancy r = new LBRE1Redundancy(frame.getRedundancyInformationForDevice(robot).getAllParameters());
            JsonObject value = new JsonObject();
            value.add("e1Rad", numbers(r.getE1()));
            value.addProperty("status", r.getStatus()); value.addProperty("turn", r.getTurn());
            return value;
        });

        // Individual fields fail independently (including on older controllers).
        scalar(out, "operationMode", 1000, () -> robot.getSafetyState().getOperationMode().name());
        scalar(out, "safetyStop", 1000, () -> robot.getSafetyState().getSafetyStopSignal().name());
        scalar(out, "emergencyStopExternal", 1000, () -> robot.getSafetyState().getEmergencyStopEx().name());
        scalar(out, "emergencyStopInternal", 1000, () -> robot.getSafetyState().getEmergencyStopInt().name());
        scalar(out, "operatorSafety", 1000, () -> robot.getSafetyState().getOperatorSafetyState().name());
        scalar(out, "enablingDevice", 1000, () -> robot.getSafetyState().getEnablingDeviceState().name());
        scalar(out, "axesPositionReferenced", 1000, () -> robot.getSafetyState().areAllAxesPositionReferenced());
        scalar(out, "axesTorqueReferenced", 1000, () -> robot.getSafetyState().areAllAxesGMSReferenced());
        scalar(out, "mastered", 1000, () -> robot.isMastered());
        scalar(out, "activeMotion", 1000, () -> robot.hasActiveMotionCommand());
        scalar(out, "programOverride", 1000, () -> robot.getController().getProgramOverride());
        scalar(out, "executionPaused", 1000, () -> ((SunriseController) robot.getController()).getExecutionService().isPaused());
        scalar(out, "executionPausedAndStopped", 1000, () -> ((SunriseController) robot.getController()).getExecutionService().isPausedAndStopped());
        scalar(out, "executionMode", 1000, () -> ((SunriseController) robot.getController()).getExecutionService().getExecutionMode().name());
        scalar(out, "activeContainers", 1000, () -> ((SunriseController) robot.getController()).getExecutionService().getActiveContainerCount());
        out.add("motor1TemperatureC", 1000, () -> numbers(robot.getTemperatures().getJointTemperatureSensorData().getTemperaturesMotor1()));
        out.add("motor2TemperatureC", 1000, () -> numbers(robot.getTemperatures().getJointTemperatureSensorData().getTemperaturesMotor2()));
        out.add("torqueSensor1TemperatureC", 1000, () -> numbers(robot.getTemperatures().getJointTemperatureSensorData().getTemperaturesGms1()));
        out.add("torqueSensor2TemperatureC", 1000, () -> numbers(robot.getTemperatures().getJointTemperatureSensorData().getTemperaturesGms2()));
        out.add("rcu1TemperatureC", 1000, () -> numbers(robot.getTemperatures().getPdsTemperatureSensorData().getTemperaturesRcu1()));
        out.add("rcu2TemperatureC", 1000, () -> numbers(robot.getTemperatures().getPdsTemperatureSensorData().getTemperaturesRcu2()));
        out.add("fcuMotorTemperatureC", 1000, () -> numbers(robot.getTemperatures().getPdsTemperatureSensorData().getTemperaturesFcuMotor()));
        out.add("fcuBrakeTemperatureC", 1000, () -> numbers(robot.getTemperatures().getPdsTemperatureSensorData().getTemperaturesFcuBrake()));

        scalar(out, "robotName", 0, () -> robot.getName());
        scalar(out, "controllerName", 0, () -> robot.getController().getName());
        scalar(out, "toolName", 0, () -> tool.getName());
        out.add("tcpOffsetFromFlange", 0, () -> pose(new Frame(robot.getFlange().transformationTo(tool.getDefaultMotionFrame()))));
        scalar(out, "toolMassKg", 0, () -> tool.getLoadData().getMass());
        out.add("toolCentreOfMass", 0, () -> pose(new Frame(tool.getLoadData().getCenterOfMass())));
        out.add("toolInertiaKgM2", 0, () -> numbers(tool.getLoadData().getInertia().getJX(),
                tool.getLoadData().getInertia().getJY(), tool.getLoadData().getInertia().getJZ()));
        out.add("jointMinimumRad", 0, () -> joints(robot.getJointLimits().getMinJointPosition().get()));
        out.add("jointMaximumRad", 0, () -> joints(robot.getJointLimits().getMaxJointPosition().get()));
        out.add("torqueSensorLimitsNm", 0, () -> numbers(robot.getTorqueSensorLimits()));
    }

    private static void scalar(OptionalReadings out, String name, long period, Callable<?> getter) {
        out.add(name, period, () -> {
            Object value = getter.call();
            if (value == null) return JsonNull.INSTANCE;
            if (value instanceof Boolean) return new JsonPrimitive((Boolean) value);
            if (value instanceof Number) return new JsonPrimitive((Number) value);
            return new JsonPrimitive(value.toString());
        });
    }

    public static JsonArray joints(double[] values) {
        if (values == null || values.length != 7) throw new IllegalArgumentException("Expected seven joint readings");
        return numbers(values);
    }

    private static JsonArray pose(Frame f) {
        return numbers(f.getX(), f.getY(), f.getZ(), Math.toDegrees(f.getAlphaRad()),
                Math.toDegrees(f.getBetaRad()), Math.toDegrees(f.getGammaRad()));
    }

    private static JsonArray wrench(ForceSensorData f) {
        return numbers(f.getTorque().getX(), f.getTorque().getY(), f.getTorque().getZ(),
                f.getForce().getX(), f.getForce().getY(), f.getForce().getZ());
    }

    /** Keep q unique for Task 10's existing parser; additional joint arrays have other names. */
    public static JsonObject sample(double time, double[] joints, JsonObject latest) {
        JsonObject row = new JsonObject();
        row.addProperty("t", time);
        row.add("q", joints(joints));
        JsonObject times = new JsonObject();
        for (String name : new String[] {"tcp", "torque", "extTorque", "extForce"}) {
            JsonObject event = latest.has(name) ? latest.getAsJsonObject(name) : null;
            boolean fresh = event != null && time - event.get("t").getAsDouble() <= .25;
            row.add(name, fresh ? event.get("value").deepCopy() : JsonNull.INSTANCE);
            times.add(name, fresh ? event.get("t").deepCopy() : JsonNull.INSTANCE);
        }
        row.add("telemetryTimes", times);
        return row;
    }
}
