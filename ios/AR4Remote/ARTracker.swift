import ARKit
import Observation
import simd

/// The raw ARKit camera pose; what it means for the arm is decided by the server (backend/teleop.py: Phone).
@MainActor @Observable
final class ARTracker: NSObject, ARSessionDelegate {
    let session = ARSession()
    private(set) var tracking = false
    private(set) var problem: String?
    private var current: simd_float4x4?
    /// Called on every camera frame (60 Hz), after the pose is updated.
    @ObservationIgnored var onFrame: (() -> Void)?

    override init() {
        super.init()
        session.delegate = self // delegateQueue nil = main
    }

    func run() {
        guard ARWorldTrackingConfiguration.isSupported else {
            problem = "ARKit is not available on this device"
            return
        }
        session.run(ARWorldTrackingConfiguration())
    }

    func pause() {
        session.pause()
        tracking = false
    }

    /// Position in metres and orientation, nil while tracking is lost.
    func pose() -> (p: SIMD3<Float>, q: simd_quatf)? {
        guard tracking, let m = current else { return nil }
        return (SIMD3(m.columns.3.x, m.columns.3.y, m.columns.3.z), simd_quatf(m))
    }

    private func update(_ transform: simd_float4x4, _ ok: Bool) {
        current = transform
        if tracking != ok { tracking = ok }
        onFrame?()
    }

    nonisolated func session(_ session: ARSession, didUpdate frame: ARFrame) {
        let transform = frame.camera.transform
        var ok = false
        if case .normal = frame.camera.trackingState { ok = true }
        MainActor.assumeIsolated { update(transform, ok) }
    }

    nonisolated func sessionWasInterrupted(_ session: ARSession) {
        MainActor.assumeIsolated { tracking = false }
    }

    nonisolated func session(_ session: ARSession, didFailWithError error: Error) {
        let text = error.localizedDescription
        MainActor.assumeIsolated {
            tracking = false
            problem = text
        }
    }
}
