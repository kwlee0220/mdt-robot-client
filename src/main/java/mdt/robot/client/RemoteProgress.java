package mdt.robot.client;

import org.jetbrains.annotations.Nullable;

import com.fasterxml.jackson.databind.JsonNode;

/**
 * 비동기 원격 연산의 진행 상황 한 건 (트윈 설계서 6.6).
 * <p>
 * 트윈은 이동 연산이 실행을 시작하면 세션 응답에 {@code progress}(계획한 궤적 길이 대비 경과, %)와 {@code message}
 * 를 싣는다. 계획 중에는 둘 다 없다. <b>추정치다</b> — 추종 지연 · 시뮬레이터 정지는 반영하지 않고, 실행 중에는
 * 99 를 넘지 않으며 정착 대기({@code phase=SETTLING})에서 100 이다. 도달 · 성공 판정에는 쓰지 않는다.
 *
 * @param operation			연산 이름.
 * @param sessionEndpoint	연산 세션 경로. 아직 모르면 {@code null}.
 * @param phase				{@code EXECUTING} · {@code SETTLING} · {@code CANCELING}. 없으면 {@code null}.
 * @param progress			0~100. 트윈이 아직 근거가 없으면(계획 중) {@code null}.
 * @param message			트윈이 준 설명. 없으면 {@code null}.
 */
public record RemoteProgress(String operation, @Nullable String sessionEndpoint, @Nullable String phase,
								@Nullable Integer progress, @Nullable String message) {
	/**
	 * 트윈의 {@code RUNNING} 세션 응답 본문에서 진행 상황을 읽는다. 형식이 맞지 않는 필드는 {@code null} 로 둔다.
	 *
	 * @param operation			연산 이름.
	 * @param sessionEndpoint	세션 경로. 본문에 {@code session_endpoint} 가 있으면 그것이 이긴다.
	 * @param body				{@code RUNNING} 응답 본문.
	 * @return	진행 상황.
	 */
	public static RemoteProgress fromJson(String operation, @Nullable String sessionEndpoint, JsonNode body) {
		JsonNode endpoint = body.get("session_endpoint");
		JsonNode phase = body.get("phase");
		JsonNode progress = body.get("progress");
		JsonNode message = body.get("message");
		return new RemoteProgress(operation,
				(endpoint != null && endpoint.isTextual()) ? endpoint.asText() : sessionEndpoint,
				(phase != null && phase.isTextual()) ? phase.asText() : null,
				(progress != null && progress.isIntegralNumber()) ? progress.asInt() : null,
				(message != null && message.isTextual()) ? message.asText() : null);
	}
}
