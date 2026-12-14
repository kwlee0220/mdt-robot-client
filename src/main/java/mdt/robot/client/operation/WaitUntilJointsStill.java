package mdt.robot.client.operation;

import java.time.Duration;
import java.time.OffsetDateTime;
import java.time.format.DateTimeParseException;
import java.util.Collections;
import java.util.EnumMap;
import java.util.Map;
import java.util.Optional;
import java.util.SortedMap;
import java.util.TreeMap;

import org.jetbrains.annotations.Nullable;

import com.fasterxml.jackson.databind.JsonNode;

import mdt.robot.client.RobotTwinClient;

import utils.Preconditions;

/**
 * joint_states의 새 유효 표본으로 팔 관절의 정착을 확인하는 관측 연산.
 * <p>
 * 파지 직후 들어 올리기 전에 쓴다. 그리퍼가 물체를 무는 동안 손목이 돌아갈 수 있는데(Isaac에서 약 0.3초,
 * panda_joint5 약 -40 mrad), 그리퍼의 at_goal은 그보다 먼저 선다. 그 사이에 다음 이동을 계획하면 MoveIt이 계획
 * 시작점과 최신 상태의 차이(허용 0.01 rad)를 넘었다며 실행을 거부한다. ee_pose는 위치만 보므로 손목 회전을 놓친다.
 * <p>
 * 이름에 {@code finger}가 든 관절은 뺀다. 파지 중에는 접촉으로 계속 떨려 정착을 막는데, 확인하려는 것은 팔이다.
 * 값은 트윈 projection joint_state_map 모양({@code value.position = {관절 이름: rad}})이다.
 * quality=OK인 표본의 모든 팔 관절이 구간 시작점에서 허용 범위 안에 머무르고, 로컬 경과 시간과 received_at 차이가
 * 모두 quiet 이상이면 SETTLED 결과를 반환한다. 결과의 sample은 마지막 유효 응답 전체이고 positions()는 그 관절 위치다.
 * 같은 캐시 표본은 건너뛰며, 무효 표본·시각 역행·stamp 유무 변경·관절 이름 집합 변경·허용 범위 초과는 구간을 재시작한다.
 * <p>
 * 정착 상한 초과는 TIMEOUT/NO_VALID_SAMPLE 결과(goalReached=false)로 정상 완료한다. timeout=0이면 조회하지 않는다.
 * 통신 오류는 FAILED이며 run()/get()의 ExecutionException에 원인을 담는다. 취소·인터럽트 계약은
 * {@link WaitUntilJointsStill}과 같다.
 */
public final class WaitUntilJointsStill extends AbstractObservationOperation<WaitUntilJointsStill.Result, WaitUntilJointsStill.Result> {
	/**
	 * 정착 확인의 매개변수.
	 *
	 * @param timeout	정착을 기다릴 상한. 0 이상.
	 * @param toleranceRad	구간 시작 위치에서 각 팔 관절이 머물러야 하는 범위(rad). 0 이상.
	 * @param quiet		정착으로 볼 최소 구간 길이. 양수.
	 * @param poll		조회 주기. 양수.
	 * 값이 null이거나 범위를 벗어난 경우, 기간이 나노초 long 범위를 넘는 경우 IllegalArgumentException이다.
	 */
	public record Options(Duration timeout, double toleranceRad, Duration quiet, Duration poll) {
		/** 상한 3초, 2 mrad, 0.2초 구간, 50 ms 조회. Isaac 실측 정착은 1 mrad 기준 0.22~0.25초였다. */
		public static final Options DEFAULT = new Options(Duration.ofSeconds(3), 0.002,
																		Duration.ofMillis(200), Duration.ofMillis(50));

		public Options {
			Preconditions.checkNotNullArgument(timeout, "timeout is null");
			Preconditions.checkNotNullArgument(quiet, "quiet is null");
			Preconditions.checkNotNullArgument(poll, "poll is null");
			Preconditions.checkArgument(!timeout.isNegative(), "timeout must not be negative");
			Preconditions.checkArgument(Double.isFinite(toleranceRad) && toleranceRad >= 0,
					"toleranceRad must be finite and nonnegative");
			Preconditions.checkArgument(!quiet.isNegative() && !quiet.isZero(), "quiet must be positive");
			Preconditions.checkArgument(!poll.isNegative() && !poll.isZero(), "poll must be positive");
			nanos(timeout); nanos(quiet); nanos(poll);
		}

		/** 상한만 바꾼다. */
		public Options withTimeout(Duration value) {
			return new Options(value, toleranceRad, quiet, poll);
		}
	}

	/** 관측 결과 분류. TIMEOUT은 계속 움직였다는 확정 판정이 아니다. */
	public enum Outcome { NOT_STARTED, OBSERVING, SETTLED, NO_VALID_SAMPLE, TIMEOUT, CANCELLED, FAILED }

	public enum Rejection {
		QUALITY_NOT_OK, RECEIVED_AT_MISSING, RECEIVED_AT_INVALID, POSITION_MISSING, POSITION_INVALID,
		STAMP_INVALID, STAMP_OUT_OF_RANGE
	}

	public enum ResetReason { INVALID_SAMPLE, TIME_REWOUND, STAMP_KIND_CHANGED, JOINT_SET_CHANGED, POSITION_OUT_OF_RANGE }

	/**
	 * 일관된 불변 진단 스냅샷. reads = validSamples + rejectedSamples + lateSamples다.
	 * freshSamples는 유효 표본 중 중복이 아닌 표본 수이며 시각 역행 표본도 포함한다.
	 * 구간 재시작(resets)은 처음 구간을 잡는 경우를 제외한다. 마지막 거부/재시작 이유는 이후에도 유지한다.
	 */
	public record Diagnostics(long reads, long validSamples, long freshSamples, long duplicates, long rejectedSamples,
			long lateSamples, long resets, Map<Rejection,Long> rejections,
			@Nullable Rejection lastRejection, @Nullable ResetReason lastReset) implements ObservationDiagnostics<Rejection> {
		public Diagnostics { rejections = Map.copyOf(rejections); }
		@Override public long newSamples() { return freshSamples; }
		@Override public long duplicateSamples() { return duplicates; }
		@Override public long resetCount() { return resets; }
		@Override public Map<Rejection,Long> rejectionCounts() { return rejections; }
	}

	/**
	 * 관측 결과. sample은 정착을 확인한 마지막 유효 응답 전체(SETTLED일 때만)이며 읽기 전용이다.
	 * TIMEOUT은 유효 표본이 있었지만 정착을 확인하지 못한 경우, NO_VALID_SAMPLE은 유효 표본 0건이다.
	 * 취소·실패 시에도 getProgress()로 조회한다.
	 */
	public record Result(Outcome outcome, Optional<JsonNode> sample, Duration elapsed, Diagnostics diagnostics)
			implements StepVerdict {
		@Override public boolean goalReached() { return outcome == Outcome.SETTLED; }
		@Override public @Nullable String failureReason() { return goalReached() ? null : "팔 관절 정착 확인 불가: " + summary(); }
		/** 정착을 확인한 팔 관절 위치(관절 이름 → rad, 이름순). 손가락 관절은 없다. */
		public Optional<SortedMap<String,Double>> positions() { return sample.flatMap(Sample::armPositions); }
		public String summary() {
			return String.format("%s: 유효 표본 %d건, 새 표본 %d건, 중복 %d건, 거부 %d건, 상한 이후 %d건, 구간 재시작 %d회%s%s",
					outcome, diagnostics.validSamples(), diagnostics.freshSamples(), diagnostics.duplicates(),
					diagnostics.rejectedSamples(), diagnostics.lateSamples(), diagnostics.resets(),
					diagnostics.lastRejection() == null ? "" : ", 마지막 거부=" + diagnostics.lastRejection(),
					diagnostics.lastReset() == null ? "" : ", 마지막 재시작=" + diagnostics.lastReset());
		}
	}

	// 작업 스레드만 Stats를 변경하고, volatile로 불변 스냅샷을 게시한다.
	private final Stats m_stats = new Stats();

	/**
	 * 실행 중에도 안전하게 읽을 수 있는 최신 게시 스냅샷이다. 이후 호출에서는 값이 달라질 수 있다.
	 * 실행이 종료된 뒤에는 최종 값이다. 진행 중인 HTTP 응답은 처리되기 전까지 집계하지 않는다.
	 * 관측 단계의 상태(outcome)는 getProgress()에 있다.
	 */
	@Override public Diagnostics getDiagnostics() { return getProgress().diagnostics(); }

	private final RobotTwinClient m_twin;
	private final Options m_options;
	private final long m_timeoutNanos;
	private final long m_quietNanos;
	private final long m_pollNanos;
	private long m_started;
	private boolean m_observationStarted;

	public WaitUntilJointsStill(RobotTwinClient twin) {
		this(twin, Options.DEFAULT);
	}

	public WaitUntilJointsStill(RobotTwinClient twin, Options options) {
		Preconditions.checkNotNullArgument(twin, "twin is null");
		Preconditions.checkNotNullArgument(options, "options is null");
		m_twin = twin;
		m_options = options;
		m_timeoutNanos = nanos(options.timeout());
		m_quietNanos = nanos(options.quiet());
		m_pollNanos = nanos(options.poll());
		publishProgress(m_stats.result(Outcome.NOT_STARTED, null, Duration.ZERO));
	}

	@Override protected void onObservationStarted() {
		m_started = System.nanoTime();
		m_observationStarted = true;
		publishProgress(m_stats.result(Outcome.OBSERVING, null, Duration.ZERO));
	}

	@Override protected Result observe() throws InterruptedException {
		JsonNode settled = observe(m_stats, m_started);
		Outcome outcome = settled != null ? Outcome.SETTLED : m_stats.valid == 0 ? Outcome.NO_VALID_SAMPLE : Outcome.TIMEOUT;
		return m_stats.result(outcome, settled, elapsed());
	}

	@Override protected void onObservationCompleted(Result result) { publishProgress(result); }

	@Override protected void onObservationStopped(boolean cancelled) {
		publishProgress(m_stats.result(cancelled ? Outcome.CANCELLED : Outcome.FAILED, null, elapsed()));
	}

	private Duration elapsed() {
		return m_observationStarted ? Duration.ofNanos(System.nanoTime() - m_started) : Duration.ZERO;
	}

	private void publishObserving(Stats stats) {
		publishProgress(stats.result(Outcome.OBSERVING, null, elapsed()));
	}

	/** 정착을 확인한 응답 전체. 확인하지 못하면 null. */
	private @Nullable JsonNode observe(Stats stats, long started) throws InterruptedException {
		double quietSec = m_quietNanos / 1e9;
		SortedMap<String,Double> anchor = null;
		Double lastReceived = null;
		Long lastStamp = null;
		long stillSince = 0;
		double sampleSince = 0;
		while ( System.nanoTime() - started < m_timeoutNanos ) {
			checkStopped();
			JsonNode body = m_twin.readRaw("joint_states");
			checkStopped();
			long now = System.nanoTime();
			++stats.reads;
			if ( now - started >= m_timeoutNanos ) {
				++stats.late;
				publishObserving(stats);
				break; // 늦게 도착한 표본은 유효/무효 판정에도 쓰지 않는다.
			}
			ParsedSample parsed = Sample.parse(body);
			Sample sample = parsed.sample();
			if ( sample == null ) {
				++stats.rejected;
				stats.lastRejection = parsed.rejection();
				stats.rejections.merge(parsed.rejection(), 1L, Long::sum);
				if ( anchor != null ) { stats.reset(ResetReason.INVALID_SAMPLE); }
				anchor = null;
			}
			else {
				++stats.valid;
				// 시각 역행·stamp 유무 변경을 먼저 본다. 이것들은 같은 시각 값이 하나 겹쳐도 구간을 다시 시작해야 하므로,
				// 둘 다 아닐 때만 중복으로 센다(WaitUntilObjectStill과 같은 순서).
				boolean rewound = (lastReceived != null && sample.receivedAt < lastReceived)
						|| (sample.stamp != null && lastStamp != null && sample.stamp < lastStamp);
				boolean stampKindChanged = lastReceived != null && (sample.stamp == null) != (lastStamp == null);
				boolean duplicate = !rewound && !stampKindChanged
						&& ((lastReceived != null && sample.receivedAt == lastReceived)
							|| (sample.stamp != null && sample.stamp.equals(lastStamp)));
				if ( duplicate ) { ++stats.duplicates; }
				else {
					++stats.fresh;
					boolean jointsChanged = anchor != null && !anchor.keySet().equals(sample.positions.keySet());
					boolean moved = anchor != null && !jointsChanged
									&& maxDiff(sample.positions, anchor) > m_options.toleranceRad();
					if ( anchor == null || rewound || stampKindChanged || jointsChanged || moved ) {
						if ( anchor != null ) {
							stats.reset(rewound ? ResetReason.TIME_REWOUND : stampKindChanged
									? ResetReason.STAMP_KIND_CHANGED : jointsChanged
									? ResetReason.JOINT_SET_CHANGED : ResetReason.POSITION_OUT_OF_RANGE);
						}
						anchor = sample.positions;
						stillSince = now;
						sampleSince = sample.receivedAt;
					}
					else if ( (now - stillSince) / 1e9 >= quietSec && sample.receivedAt - sampleSince >= quietSec ) {
						return sample.body;
					}
					lastReceived = sample.receivedAt;
					lastStamp = sample.stamp;
				}
			}
			publishObserving(stats);
			sleepNanos(Math.min(m_pollNanos, Math.max(0, m_timeoutNanos - (System.nanoTime() - started))));
		}
		return null;
	}

	private static long nanos(Duration value) {
		try { return value.toNanos(); }
		catch ( ArithmeticException e ) { throw new IllegalArgumentException("observation duration is too large: " + value, e); }
	}

	private static double maxDiff(SortedMap<String,Double> a, SortedMap<String,Double> b) {
		double max = 0;
		for ( Map.Entry<String,Double> e : a.entrySet() ) {
			max = Math.max(max, Math.abs(e.getValue() - b.get(e.getKey())));
		}
		return max;
	}

	private static void sleepNanos(long nanos) throws InterruptedException {
		if ( nanos > 0 ) { Thread.sleep(nanos / 1_000_000, (int)(nanos % 1_000_000)); }
	}

	private static final class Stats {
		long reads, valid, fresh, duplicates, rejected, late, resets;
		final Map<Rejection,Long> rejections = new EnumMap<>(Rejection.class);
		Rejection lastRejection;
		ResetReason lastReset;

		void reset(ResetReason reason) { ++resets; lastReset = reason; }

		Result result(Outcome outcome, @Nullable JsonNode sample, Duration elapsed) {
			return new Result(outcome, Optional.ofNullable(sample), elapsed,
					new Diagnostics(reads, valid, fresh, duplicates, rejected, late, resets, rejections, lastRejection, lastReset));
		}
	}

	private record ParsedSample(@Nullable Sample sample, @Nullable Rejection rejection) {
		static ParsedSample rejected(Rejection reason) { return new ParsedSample(null, reason); }
	}

	/** 거부 이유를 포함하여 표본을 검증한다. 원래 응답/위치는 진단 스냅샷에 넣지 않는다. */
	private record Sample(JsonNode body, SortedMap<String,Double> positions, double receivedAt, @Nullable Long stamp) {
		/** 응답의 팔 관절 위치. 유효하지 않으면 비어 있다. */
		static Optional<SortedMap<String,Double>> armPositions(JsonNode body) {
			return Optional.ofNullable(parse(body).sample()).map(Sample::positions);
		}

		static ParsedSample parse(JsonNode body) {
			if ( body == null || !"OK".equals(body.path("quality").asText()) ) {
				return ParsedSample.rejected(Rejection.QUALITY_NOT_OK);
			}
			JsonNode receivedNode = body.get("received_at");
			if ( receivedNode == null || receivedNode.isNull() ) {
				return ParsedSample.rejected(Rejection.RECEIVED_AT_MISSING);
			}
			if ( !receivedNode.isTextual() ) { return ParsedSample.rejected(Rejection.RECEIVED_AT_INVALID); }
			OffsetDateTime received;
			try {
				// Z와 명시적 오프셋을 모두 허용하되, 시간대가 없는 문자열은 거부한다.
				received = OffsetDateTime.parse(receivedNode.textValue());
			}
			catch ( DateTimeParseException e ) { return ParsedSample.rejected(Rejection.RECEIVED_AT_INVALID); }
			double receivedAt = received.toEpochSecond() + received.getNano() / 1e9;
			JsonNode value = body.get("value");
			JsonNode position = value == null ? null : value.get("position");
			if ( position == null || !position.isObject() ) { return ParsedSample.rejected(Rejection.POSITION_MISSING); }
			SortedMap<String,Double> positions = new TreeMap<>();
			for ( Map.Entry<String,JsonNode> e : position.properties() ) {
				if ( e.getKey().contains("finger") ) { continue; }
				JsonNode v = e.getValue();
				if ( v == null || !v.isNumber() || !Double.isFinite(v.doubleValue()) ) {
					return ParsedSample.rejected(Rejection.POSITION_INVALID);
				}
				positions.put(e.getKey(), v.doubleValue());
			}
			if ( positions.isEmpty() ) { return ParsedSample.rejected(Rejection.POSITION_MISSING); }
			positions = Collections.unmodifiableSortedMap(positions);
			Long stamp = null;
			JsonNode stampNode = body.get("stamp");
			if ( stampNode != null && !stampNode.isNull() ) {
				JsonNode sec = stampNode.get("sec"), nsec = stampNode.get("nanosec");
				if ( sec == null || nsec == null || !sec.isIntegralNumber() || !nsec.isIntegralNumber() ) {
					return ParsedSample.rejected(Rejection.STAMP_INVALID);
				}
				if ( !sec.canConvertToLong() || !nsec.canConvertToLong() ) {
					return ParsedSample.rejected(Rejection.STAMP_OUT_OF_RANGE);
				}
				long ns = nsec.longValue();
				if ( ns < 0 || ns >= 1_000_000_000L ) { return ParsedSample.rejected(Rejection.STAMP_OUT_OF_RANGE); }
				try { stamp = Math.addExact(Math.multiplyExact(sec.longValue(), 1_000_000_000L), ns); }
				catch ( ArithmeticException e ) { return ParsedSample.rejected(Rejection.STAMP_OUT_OF_RANGE); }
			}
			return new ParsedSample(new Sample(body, positions, receivedAt, stamp), null);
		}
	}
}
