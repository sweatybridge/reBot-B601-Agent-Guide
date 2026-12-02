/* Locate a tap in the arm frame, ported from web/locate.js `tipTarget`.
 *
 * The tip is the direct intersection of the tap ray with plane_z + height:
 * its x/y move along the ray as the height changes.
 */
import Foundation

public struct TipTarget: Codable, Equatable {
    public var tip: [Double]
    public var pixel: [Double]
    public var tap: TapPixel
    public var turn: Int
    public var via: [[Double]]?
    public var action: String?
    public var yawDeg: Double?
    public var yawSymmetric: Bool?
    public var closeWidthMm: Double?

    public struct TapPixel: Codable, Equatable {
        public var u: Double
        public var v: Double
        public init(u: Double, v: Double) {
            self.u = u
            self.v = v
        }
    }

    enum CodingKeys: String, CodingKey {
        case tip, pixel, tap, turn, via, action
        case yawDeg = "yaw_deg"
        case yawSymmetric = "yaw_symmetric"
        case closeWidthMm = "close_width_mm"
    }

    public init(tip: [Double], pixel: [Double], tap: TapPixel, turn: Int,
                via: [[Double]]? = nil, action: String? = nil,
                yawDeg: Double? = nil, yawSymmetric: Bool? = nil,
                closeWidthMm: Double? = nil) {
        self.tip = tip
        self.pixel = pixel
        self.tap = tap
        self.turn = turn
        self.via = via
        self.action = action
        self.yawDeg = yawDeg
        self.yawSymmetric = yawSymmetric
        self.closeWidthMm = closeWidthMm
    }
}

public enum Locate {
    public static func tipTarget(calibration: Calibration, T: Mat4, u: Double, v: Double,
                                 planeZ: Double, tapHeight: Double,
                                 videoWidth: Int, videoHeight: Int, turn: Int?) throws -> TipTarget {
        let width = videoWidth > 0 ? videoWidth : calibration.imageSize[0]
        let heightPx = videoHeight > 0 ? videoHeight : calibration.imageSize[1]
        guard tapHeight.isFinite else { throw GeometryError.message("the tap height is not a number") }

        let applied: Int
        if let turn {
            applied = ((turn % 4) + 4) % 4
        } else {
            let guessed = CameraGeometry.shapeTurn(calibrationSize: calibration.imageSize,
                                                   frameSize: [width, heightPx])
            guard guessed >= 0 else {
                throw GeometryError.message("the stream turn is unknown and the frame shape does not determine it")
            }
            applied = guessed
        }
        let at: (Double, Double)
        let camera: CameraIntrinsics
        if applied != 0 {
            let rotated = CameraGeometry.mapPixel(u: u, v: v, size: [width, heightPx], turns: applied)
            let uprightW = Double(applied % 2 != 0 ? heightPx : width)
            let uprightH = Double(applied % 2 != 0 ? width : heightPx)
            at = (rotated.0 * Double(calibration.imageSize[0]) / uprightW,
                  rotated.1 * Double(calibration.imageSize[1]) / uprightH)
            camera = try CameraGeometry.makeCamera(calibration,
                                                   videoWidth: calibration.imageSize[0],
                                                   videoHeight: calibration.imageSize[1])
        } else {
            at = (u, v)
            camera = try CameraGeometry.makeCamera(calibration, videoWidth: width, videoHeight: heightPx)
        }
        let tip = try CameraGeometry.rayPlane(camera: camera, T: T, u: at.0, v: at.1,
                                              planeZ: planeZ + tapHeight).point
        return TipTarget(tip: tip, pixel: [u, v], tap: .init(u: u, v: v), turn: applied)
    }

    /// Reverses marker targets for Undo replay, matching web/markers.js `reverseTargets`.
    /// Marker `k+1`'s incoming vias become marker `k`'s incoming vias in reverse order.
    public static func reverseTargets(_ targets: [TipTarget]) -> [TipTarget] {
        guard !targets.isEmpty else { return [] }
        let n = targets.count
        var out: [TipTarget] = []
        out.reserveCapacity(n)
        for i in 0..<n {
            let origIdx = n - 1 - i
            var copy = targets[origIdx]
            copy.via = nil
            if i > 0 {
                let prevOrig = targets[origIdx + 1]
                if let prevVias = prevOrig.via, !prevVias.isEmpty {
                    copy.via = Array(prevVias.reversed())
                }
            }
            out.append(copy)
        }
        return out
    }

    /// `solveTag`: find the tag in the tapped frame and solve T_base_cam.
    public static func solveTag(gray: GrayImage, calibration: Calibration,
                                marker: MarkerConfig, planeZ: Double) throws -> Mat4 {
        guard let found = ArucoDetector.detectFrame(gray) else {
            throw GeometryError.message("the base tag is not in the tapped frame")
        }
        let scaled = try CameraGeometry.scaleCalibration(calibration, width: gray.width, height: gray.height)
        guard let pose = ArucoPose.poseFromCorners(corners: found.corners, calibration: scaled,
                                                   marker: marker, planeZ: planeZ) else {
            throw GeometryError.message("the base tag pose could not be solved")
        }
        return pose.TBaseCam
    }
}
