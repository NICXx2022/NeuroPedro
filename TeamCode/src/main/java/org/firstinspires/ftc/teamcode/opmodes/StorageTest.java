    package org.firstinspires.ftc.teamcode.opmodes;

    import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
    import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
    import com.qualcomm.robotcore.util.ElapsedTime;

    import org.firstinspires.ftc.teamcode.control.IntakeController;
    import org.firstinspires.ftc.teamcode.subsystems.Intake;
    import org.firstinspires.ftc.teamcode.subsystems.Stopper;
    import org.firstinspires.ftc.teamcode.subsystems.Storage;
    import org.firstinspires.ftc.teamcode.subsystems.Transfer;
    import org.firstinspires.ftc.teamcode.subsystems.IntakeArm;

    /**
     * Test senzori + state machine intake / gate / transfer.
     *   INIT: D-pad st / dr = ROSU / ALBASTRU; doar citeste senzorii (pt calibrare).
     *   L2 tinut = intake     X tinut = eject manual     R2 tinut = simuleaza tragerea
     */
    @TeleOp(name = "Test Senzori", group = "Test")
    public class StorageTest extends LinearOpMode {
        @Override
        public void runOpMode() {
            Intake intake = new Intake(hardwareMap);
            Stopper gate = new Stopper(hardwareMap);
            Transfer transfer = new Transfer(hardwareMap);
            Storage storage = new Storage(hardwareMap);
            new IntakeArm(hardwareMap);   // bratul jos, ca in meci
            IntakeController ctl = new IntakeController(intake, transfer, gate, storage);
            boolean blue = false;
            ElapsedTime loop = new ElapsedTime();

            while (opModeInInit()) {
                if (gamepad1.dpadLeftWasPressed())  blue = false;
                if (gamepad1.dpadRightWasPressed()) blue = true;
                storage.read();
                telemetry.addData("Alianta (D-pad st/dr)", blue ? "ALBASTRU" : "ROSU");
                storage.addTelemetry(telemetry);
                telemetry.update();
            }
            if (isStopRequested()) return;
            ctl.setAlliance(blue);

            while (opModeIsActive()) {
                double ms = loop.milliseconds();
                loop.reset();

                storage.read();
                ctl.requestIntake(gamepad1.left_trigger > 0.1);
                ctl.requestEject(gamepad1.cross);
                ctl.setFeeding(gamepad1.right_trigger > 0.1);
                ctl.update();

                ctl.addTelemetry(telemetry);
                storage.addTelemetry(telemetry);
                telemetry.addData("Bucla", "%.0f ms", ms);
                telemetry.update();
            }
        }
    }