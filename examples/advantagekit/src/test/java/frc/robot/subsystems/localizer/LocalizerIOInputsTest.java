package frc.robot.subsystems.localizer;

import static org.junit.jupiter.api.Assertions.assertArrayEquals;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertNotNull;
import static org.junit.jupiter.api.Assertions.assertNull;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.levyishai.gtsamlocalizer.result.FrameDecision;
import com.levyishai.gtsamlocalizer.result.FrameReport;
import com.levyishai.gtsamlocalizer.result.GTSAMLocalizerResult;
import com.levyishai.gtsamlocalizer.result.Health;
import com.levyishai.gtsamlocalizer.result.InputProblemCounts;
import com.levyishai.gtsamlocalizer.runner.FaultCode;
import com.levyishai.gtsamlocalizer.runner.RunnerStatus;
import edu.wpi.first.hal.HAL;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation3d;
import java.util.Collections;
import java.util.List;
import java.util.Optional;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Test;
import org.littletonrobotics.junction.LogTable;

/** The localizer's inputs through an AdvantageKit log table, as a log and its replay carry them. */
class LocalizerIOInputsTest {
  @BeforeAll
  static void startHAL() {
    assertTrue(HAL.initialize(500, 0));
  }

  /**
   * The status, with its result, is one logged value, stored with its protobuf schema, and what a
   * replay reads back equals what the robot logged.
   */
  @Test
  void theStatusIsLoggedAsOneValueAndReadBack() {
    final LocalizerIOInputsAutoLogged logged = new LocalizerIOInputsAutoLogged();
    logged.status = createStatus();
    logged.mapText = "a saved map";
    logged.warnings = new String[] {"a warning"};
    final LogTable table = new LogTable(0);
    logged.toLog(table);

    final LocalizerIOInputsAutoLogged replayed = new LocalizerIOInputsAutoLogged();
    replayed.fromLog(table);

    assertEquals(logged.status, replayed.status);
    assertEquals(logged.status.latestResult(), replayed.status.latestResult());
    assertEquals("a saved map", replayed.mapText);
    assertArrayEquals(new String[] {"a warning"}, replayed.warnings);
    assertEquals(
        "proto:gtsamlocalizer.proto.ProtobufRunnerStatus", table.get("Status").customTypeStr);
    final LogTable root = new LogTable(0);
    logged.toLog(root.getSubtable("Localizer"));
    assertNotNull(root.getAll(false).get("/.schema/proto:gtsamlocalizer.proto"));
    assertNotNull(root.getAll(false).get("/.schema/proto:geometry3d.proto"));
  }

  /** Before the first result, the logged status has none, and neither has the replayed one. */
  @Test
  void aStatusWithoutAResultIsReadBack() {
    final LocalizerIOInputsAutoLogged logged = new LocalizerIOInputsAutoLogged();
    final LogTable table = new LogTable(0);
    logged.toLog(table);

    final LocalizerIOInputsAutoLogged replayed = new LocalizerIOInputsAutoLogged();
    replayed.status = createStatus();
    replayed.fromLog(table);

    assertEquals(RunnerStatus.EMPTY, replayed.status);
    assertNull(replayed.status.latestResult());
  }

  private static RunnerStatus createStatus() {
    final GTSAMLocalizerResult result =
        new GTSAMLocalizerResult(
            42,
            true,
            1.5,
            new Pose3d(3, 4, 0, new Rotation3d(0, 0, 1)),
            true,
            Collections.nCopies(36, 0.25),
            0.1,
            0.02,
            0.03,
            0.01,
            Health.DEGRADED,
            0.7,
            false,
            "",
            List.of(new FrameReport(1, 1.4, FrameDecision.ACCEPTED, 2, 15, 0.4, List.of(3, 8))),
            List.of(),
            1,
            Optional.empty(),
            new InputProblemCounts(0, 0, 1, 0, 2, 0, 0),
            120,
            340,
            List.of());
    return new RunnerStatus(
        result, false, true, 2, 0.004, 0.009, 0.012, 3, 1, FaultCode.NONE, "", "", false, true);
  }
}
