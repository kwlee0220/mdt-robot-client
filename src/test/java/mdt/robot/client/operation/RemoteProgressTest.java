package mdt.robot.client.operation;

import static org.junit.jupiter.api.Assertions.*;

import java.time.Duration;
import java.util.List;
import java.util.Map;
import java.util.concurrent.CopyOnWriteArrayList;
import java.util.concurrent.atomic.AtomicInteger;

import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.Timeout;

import mdt.robot.client.FakeTwinServer;
import mdt.robot.client.OperationResult;
import mdt.robot.client.RemoteProgress;
import mdt.robot.client.RobotTwinClient;

/**
 * 원격 연산의 진행 상황 (트윈 설계서 6.6).
 * <p>
 * 트윈은 이동 연산이 실행을 시작하면 {@code RUNNING} 세션 응답에 {@code progress} · {@code message} 를 싣는다.
 * 클라이언트는 바뀐 값만 알리고, 연산 객체는 최신 값을 {@code getRemoteProgress()} 로 내준다.
 */
@Timeout(10)
class RemoteProgressTest {
	private static final String MOVE = "/operations/move_to_named_target";
	private static final String SESSION = "/operations/sessions/p1";

	private FakeTwinServer m_server;

	@BeforeEach
	void setUp() throws Exception {
		m_server = new FakeTwinServer().operation("move_to_named_target", "async");
		AtomicInteger polls = new AtomicInteger();
		List<Map<String,Object>> running = List.of(
				Map.of("status", "RUNNING", "phase", "EXECUTING"),                              // 계획 중
				Map.of("status", "RUNNING", "phase", "EXECUTING", "progress", 40,
						"message", "executing trajectory (1.0s / 2.5s)"),
				Map.of("status", "RUNNING", "phase", "EXECUTING", "progress", 40,
						"message", "executing trajectory (1.0s / 2.5s)"),                       // 같다
				Map.of("status", "RUNNING", "phase", "SETTLING", "progress", 100,
						"message", "trajectory executed; waiting for the arm to settle"));
		m_server.on("POST", MOVE, req -> FakeTwinServer.json(202, Map.of("status", "RUNNING",
						"session_endpoint", FakeTwinServer.BASE + SESSION)))
				.on("GET", SESSION, req -> {
					int i = polls.getAndIncrement();
					return i < running.size() ? FakeTwinServer.json(200, running.get(i))
							: FakeTwinServer.json(200, Map.of("status", "COMPLETED",
													"outputs", Map.of("closed_loop", true)));
				});
	}

	@AfterEach
	void tearDown() throws Exception {
		m_server.close();
	}

	@Test
	void clientReportsProgressChangesOnly() {
		RobotTwinClient twin = m_server.client();
		List<RemoteProgress> seen = new CopyOnWriteArrayList<>();

		OperationResult result = twin.run("move_to_named_target", Map.of("target", "ready"),
				Duration.ofSeconds(5), ignored -> { }, seen::add);

		assertTrue(result.isCompleted());
		// POST 의 RUNNING(국면 없음) → 계획 중 → 40 → SETTLING 100. 같은 40 은 한 번만이다.
		assertEquals(java.util.Arrays.asList(null, 40, 100),
				seen.stream().skip(1).map(RemoteProgress::progress).toList());
		assertEquals("SETTLING", seen.get(seen.size() - 1).phase());
		assertTrue(seen.stream().allMatch(p -> p.operation().equals("move_to_named_target")));
		assertEquals(FakeTwinServer.BASE + SESSION, seen.get(seen.size() - 1).sessionEndpoint());
	}

	@Test
	void operationKeepsTheLatestProgressAndCallsItsListener() throws Exception {
		MoveToNamedTarget move = new MoveToNamedTarget(m_server.client(), "ready");
		assertTrue(move.getRemoteProgress().isEmpty());
		List<RemoteProgress> seen = new CopyOnWriteArrayList<>();
		move.setProgressListener(seen::add);

		ClosedLoopCheck check = move.run();

		assertTrue(check.goalReached());
		RemoteProgress last = move.getRemoteProgress().orElseThrow();
		assertEquals(100, last.progress());
		assertEquals("trajectory executed; waiting for the arm to settle", last.message());
		assertEquals(last, seen.get(seen.size() - 1));
	}

	@Test
	void aFailingListenerNeverBreaksTheOperation() throws Exception {
		MoveToNamedTarget move = new MoveToNamedTarget(m_server.client(), "ready");
		move.setProgressListener(p -> { throw new IllegalStateException("boom"); });

		assertTrue(move.run().goalReached());
		assertEquals(100, move.getRemoteProgress().orElseThrow().progress());
	}

	@Test
	void fromJsonIgnoresMalformedFields() throws Exception {
		var body = new com.fasterxml.jackson.databind.ObjectMapper().readTree(
				"{\"status\":\"RUNNING\",\"phase\":7,\"progress\":\"40\",\"message\":null}");
		RemoteProgress p = RemoteProgress.fromJson("op", "/s/1", body);
		assertEquals(new RemoteProgress("op", "/s/1", null, null, null), p);
	}
}
