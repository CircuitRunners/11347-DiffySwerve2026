
package org.firstinspires.ftc.teamcode.teleOp;

import static org.firstinspires.ftc.robotcore.external.BlocksOpModeCompanion.telemetry;

import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.configurables.annotations.IgnoreConfigurable;
import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.hardware.lynx.LynxModule;

import org.firstinspires.ftc.teamcode.subsystems.DiffySwerveSubsystem;

import java.util.List;

@Configurable
@TeleOp(name = "Diffy TeleOp")
public class SwerveTeleOp extends OpMode {
    private DiffySwerveSubsystem swerve;

    @IgnoreConfigurable
    static TelemetryManager telemetryM;

    private List<LynxModule> hubs;

    @Override
    public void init() {
        swerve = new DiffySwerveSubsystem(hardwareMap);

        hubs = hardwareMap.getAll(LynxModule.class);

        for (LynxModule hub : hubs) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
        }

        telemetryM = PanelsTelemetry.INSTANCE.getTelemetry();
        telemetryM.addLine("Testing");
        telemetryM.update(telemetry);
    }

    @Override
    public void loop() {
        long loopStart = System.nanoTime();

        for (LynxModule hub : hubs) {
            hub.clearBulkCache();
        }

        double y = -(double) Math.round(gamepad1.left_stick_y * 100) / 100;
        double x = (double) Math.round(gamepad1.left_stick_x * 100) / 100;

        double rotation = gamepad1.right_stick_x;

        swerve.drive(x, y, rotation);
        swerve.update();

        double loopTime = (System.nanoTime() - loopStart) / 1_000_000.0;

        telemetryM.addData("Target A:", swerve.getLeftAngle());
        telemetryM.addData("Target B:", swerve.getRightAngle());
        telemetryM.addData("Error A:", swerve.getLeftError());
        telemetryM.addData("Error B:", swerve.getRightError());
        telemetryM.addData("x:", x);
        telemetryM.addData("y:", y);
        telemetryM.addData("rotation:", rotation);
        telemetryM.addData("Loop Time (ms):", loopTime);
        telemetryM.addData("Loop Frequency (Hz):", 1000.0 / loopTime);

        telemetryM.update(telemetry);
    }

    @Override
    public void stop() {
        swerve.stop();
    }
}
