package mdt.robot.client.operation;

import static org.junit.jupiter.api.Assertions.*;

import java.time.Duration;
import java.time.Instant;
import java.util.HashMap;
import java.util.Map;
import java.util.SortedMap;
import java.util.TreeMap;
import java.util.concurrent.atomic.AtomicInteger;

import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.Timeout;

import okhttp3.mockwebserver.MockResponse;

import mdt.robot.client.FakeTwinServer;

@Timeout(10)
class WaitUntilJointsStillTest {
	private static final String JOINTS = "/variables/joint_states";
	private static final WaitUntilJointsStill.Options FAST = new WaitUntilJointsStill.Options(Duration.ofSeconds(2), 0.002,
			Duration.ofMillis(60), Duration.ofMillis(10));
	private FakeTwinServer m_server;

	@BeforeEach void setUp() throws Exception { m_server = new FakeTwinServer(); }
	@AfterEach void tearDown() throws Exception { m_server.close(); }

	@Test void stillArmSettlesAndReportsArmJointsOnly() throws Exception {
		m_server.on("GET", JOINTS, req -> sample(0.5, 0.02, "OK"));
		WaitUntilJointsStill.Result result = new WaitUntilJointsStill(m_server.client(), FAST).run();
		assertTrue(result.goalReached());
		SortedMap<String,Double> positions = result.positions().orElseThrow();
		assertEquals(7, positions.size());
		assertFalse(positions.keySet().stream().anyMatch(name -> name.contains("finger")));
		assertEquals(0.5, positions.get("panda_joint5"));
	}

	@Test void jitteringFingersDoNotBlockSettling() throws Exception {
		AtomicInteger reads = new AtomicInteger();
		m_server.on("GET", JOINTS, req -> sample(0.5, reads.incrementAndGet() % 2 == 0 ? 0.023 : 0.02, "OK"));
		assertTrue(new WaitUntilJointsStill(m_server.client(), FAST).run().goalReached());
	}

	@Test void turningWristWaitsUntilItStops() throws Exception {
		// 파지 중 손목이 돌다가(읽을 때마다 -5 mrad) 8번째 읽기부터 멈춘다.
		AtomicInteger reads = new AtomicInteger();
		m_server.on("GET", JOINTS, req -> sample(0.5 - 0.005 * Math.min(reads.incrementAndGet(), 8), 0.02, "OK"));
		WaitUntilJointsStill wait = new WaitUntilJointsStill(m_server.client(), FAST);
		WaitUntilJointsStill.Result result = wait.run();
		assertTrue(result.goalReached());
		assertEquals(0.46, result.positions().orElseThrow().get("panda_joint5"), 1e-9);
		assertEquals(WaitUntilJointsStill.ResetReason.POSITION_OUT_OF_RANGE, wait.getDiagnostics().lastReset());
		assertTrue(reads.get() > 8);
	}

	@Test void armThatKeepsMovingTimesOut() throws Exception {
		AtomicInteger reads = new AtomicInteger();
		m_server.on("GET", JOINTS, req -> sample(0.5 - 0.005 * reads.incrementAndGet(), 0.02, "OK"));
		WaitUntilJointsStill.Result result = new WaitUntilJointsStill(m_server.client(),
																	FAST.withTimeout(Duration.ofMillis(300))).run();
		assertFalse(result.goalReached());
		assertEquals(WaitUntilJointsStill.Outcome.TIMEOUT, result.outcome());
		assertTrue(result.failureReason().startsWith("팔 관절 정착 확인 불가"));
	}

	@Test void staleSamplesNeverSettle() throws Exception {
		m_server.on("GET", JOINTS, req -> sample(0.5, 0.02, "STALE"));
		WaitUntilJointsStill wait = new WaitUntilJointsStill(m_server.client(), FAST.withTimeout(Duration.ofMillis(200)));
		assertEquals(WaitUntilJointsStill.Outcome.NO_VALID_SAMPLE, wait.run().outcome());
		assertEquals(WaitUntilJointsStill.Rejection.QUALITY_NOT_OK, wait.getDiagnostics().lastRejection());
	}

	@Test void nonNumericJointIsRejected() throws Exception {
		m_server.on("GET", JOINTS, req -> {
			Map<String,Object> body = body(0.5, 0.02, "OK");
			@SuppressWarnings("unchecked")
			Map<String,Object> position = (Map<String,Object>)((Map<String,Object>)body.get("value")).get("position");
			position.put("panda_joint3", "nan");
			return FakeTwinServer.json(200, body);
		});
		WaitUntilJointsStill wait = new WaitUntilJointsStill(m_server.client(), FAST.withTimeout(Duration.ofMillis(200)));
		assertEquals(WaitUntilJointsStill.Outcome.NO_VALID_SAMPLE, wait.run().outcome());
		assertEquals(WaitUntilJointsStill.Rejection.POSITION_INVALID, wait.getDiagnostics().lastRejection());
	}

	@Test void optionsAreValidated() {
		assertThrows(IllegalArgumentException.class,
					() -> new WaitUntilJointsStill.Options(Duration.ofSeconds(1), Double.NaN, Duration.ofMillis(10), Duration.ofMillis(10)));
		assertThrows(IllegalArgumentException.class,
					() -> new WaitUntilJointsStill.Options(Duration.ofSeconds(1), 0.002, Duration.ZERO, Duration.ofMillis(10)));
		assertThrows(IllegalArgumentException.class, () -> new WaitUntilJointsStill(null));
	}

	private static MockResponse sample(double joint5, double finger, String quality) {
		return FakeTwinServer.json(200, body(joint5, finger, quality));
	}

	private static Map<String,Object> body(double joint5, double finger, String quality) {
		Map<String,Object> position = new TreeMap<>();
		for ( int i = 1; i <= 7; ++i ) { position.put("panda_joint" + i, 0.1 * i); }
		position.put("panda_joint5", joint5);
		position.put("panda_finger_joint1", finger);
		position.put("panda_finger_joint2", finger);
		Map<String,Object> result = new HashMap<>();
		result.put("quality", quality);
		result.put("received_at", Instant.now().toString());
		result.put("value", new HashMap<>(Map.of("position", position, "velocity", Map.of(), "effort", Map.of())));
		return result;
	}
}
