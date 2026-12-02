/* Wire models for the capture server routes the phone page uses.
 * Only the fields the client reads are declared; the rest is ignored.
 */
import Foundation

public struct StreamTurn: Codable, Equatable {
    public var turns: Int?
    public var source: String?
}

public struct RigInfo: Codable, Equatable {
    public var fingerprint: String?
}

/// GET /reach.json
public struct ReachConfig: Codable {
    public var ok: Bool?
    public var mode: String?
    public var toolAxis: String?
    public var planeZ: Double
    public var hoverM: Double
    public var verticalHoverM: Double?
    public var minZ: Double?
    public var verticalMinZ: Double?
    public var tipM: Double
    public var marker: MarkerConfig?
    public var calibration: Calibration
    public var streamTurn: StreamTurn?
    public var TBaseCam: Mat4?
    public var rig: RigInfo?

    enum CodingKeys: String, CodingKey {
        case ok, mode
        case toolAxis = "tool_axis"
        case planeZ = "plane_z"
        case hoverM = "hover_m"
        case verticalHoverM = "vertical_hover_m"
        case minZ = "min_z"
        case verticalMinZ = "vertical_min_z"
        case tipM = "tip_m"
        case marker, calibration
        case streamTurn = "stream_turn"
        case TBaseCam = "T_base_cam"
        case rig
    }
}

/// GET /health (the fields phone.html reads).
public struct Health: Codable {
    public var ok: Bool?
    public var latest: String?
    public var whip: String?
    public var mode: String?
    public var rig: RigInfo?
    public var planeZ: Double?
    public var hoverM: Double?
    public var verticalHoverM: Double?
    public var minZ: Double?
    public var verticalMinZ: Double?
    public var execute: Bool?
    public var streamTurn: StreamTurn?

    enum CodingKeys: String, CodingKey {
        case ok, latest, whip, mode, rig, execute
        case planeZ = "plane_z"
        case hoverM = "hover_m"
        case verticalHoverM = "vertical_hover_m"
        case minZ = "min_z"
        case verticalMinZ = "vertical_min_z"
        case streamTurn = "stream_turn"
    }
}

/// Options sent with POST /sequence.
public struct SequenceOptions: Codable, Equatable {
    public var toolAxis: String
    public var entry: String

    enum CodingKeys: String, CodingKey {
        case toolAxis = "tool_axis"
        case entry
    }

    public init(toolAxis: String, entry: String) {
        self.toolAxis = toolAxis
        self.entry = entry
    }
}

/// Request body for POST /sequence.
public struct SequenceRequest: Codable, Equatable {
    public var targets: [TipTarget]
    public var options: SequenceOptions

    public init(targets: [TipTarget], options: SequenceOptions) {
        self.targets = targets
        self.options = options
    }
}

/// Structured planner refusal advice for preview-only auto-snap.
public struct SequenceAdvice: Codable, Equatable {
    public var kind: String?
    public var marker: Int?
    public var tip: [Double]?
    public var distanceMm: Double?
    public var toolAxis: String?
    public var yawDeg: Double?

    enum CodingKeys: String, CodingKey {
        case kind, marker, tip
        case distanceMm = "distance_mm"
        case toolAxis = "tool_axis"
        case yawDeg = "yaw_deg"
    }

    public init(kind: String? = nil, marker: Int? = nil, tip: [Double]? = nil,
                distanceMm: Double? = nil, toolAxis: String? = nil, yawDeg: Double? = nil) {
        self.kind = kind
        self.marker = marker
        self.tip = tip
        self.distanceMm = distanceMm
        self.toolAxis = toolAxis
        self.yawDeg = yawDeg
    }
}

/// POST /sequence response.
public struct SequenceResponse: Codable {
    public struct Plan: Codable {
        public struct Summary: Codable {
            public var markers: Int?
            public var waypoints: Int?
            public var durationS: Double?
            enum CodingKeys: String, CodingKey {
                case markers, waypoints
                case durationS = "duration_s"
            }
        }
        public var id: String?
        public var summary: Summary?
        public var execute: Bool?
    }
    public var ok: Bool?
    public var plan: Plan?
    public var execute: Bool?
    public var error: String?
    public var stage: String?
    public var advice: SequenceAdvice?
}

/// POST /execute response.
public struct ExecuteResponse: Codable {
    public var ok: Bool?
    public var error: String?
}

/// POST /capture response.
public struct CaptureResponse: Codable {
    public var ok: Bool?
    public var id: String?
    public var error: String?
}

/// A generic error body ({ok:false, error:"..."} or plain text).
public struct ServerError: Codable {
    public var ok: Bool?
    public var error: String?
}

/// GET /pose (proxied to the arm gateway): the rebot-edge pose dump.
public struct PoseResponse: Codable {
    public struct Pose: Codable {
        public var q: [Double]?
    }
    public var ok: Bool?
    public var pose: Pose?
    public var error: String?
}
