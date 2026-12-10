import Foundation
import Observation
import simd

/// What the server sends 10 times a second (backend/server.py: remote_snapshot).
struct RobotState: Decodable {
    struct Remote: Decodable {
        let active: Bool
        let dry: Bool
        let clamped: Bool
        let preview: [Double]?
        let reason: String?
    }
    let teensy: String?
    let nano: String?
    let joints: [Double]?
    let busy: String?
    let stopped: Bool
    let gripper: Double?
    let calibrated: Bool
    let grip: [Int] // closed, open
    let remote: Remote
}

@MainActor @Observable
final class RemoteClient {
    private(set) var state: RobotState?
    private(set) var error: String?
    private var socket: URLSessionWebSocketTask?
    private var generation = 0
    private var seq = 0

    var online: Bool { state != nil }

    func connect(host: String, code: String) {
        disconnect()
        guard let url = URL(string: "ws://\(host):8771/remote"), !host.isEmpty, !code.isEmpty else {
            error = "Enter the address and code in Settings"
            return
        }
        error = nil
        var request = URLRequest(url: url, timeoutInterval: 5)
        request.setValue("Bearer \(code)", forHTTPHeaderField: "Authorization")
        let task = URLSession.shared.webSocketTask(with: request)
        socket = task
        task.resume()
        let mine = generation
        Task { await receive(task, mine, host, code) }
    }

    func disconnect() {
        generation += 1
        socket?.cancel(with: .goingAway, reason: nil)
        socket = nil
        state = nil
    }

    private func receive(_ task: URLSessionWebSocketTask, _ mine: Int, _ host: String, _ code: String) async {
        do {
            while mine == generation {
                if case .string(let text) = try await task.receive(), mine == generation {
                    state = try JSONDecoder().decode(RobotState.self, from: Data(text.utf8))
                }
            }
        } catch {
            guard mine == generation else { return }
            state = nil
            switch (task.response as? HTTPURLResponse)?.statusCode {
            case 401: self.error = "Wrong code"; return // retrying can't help
            case 409: self.error = "Another phone is already in control"
            default: self.error = "No connection to the server"
            }
            try? await Task.sleep(for: .seconds(2))
            if mine == generation { connect(host: host, code: code) }
        }
    }

    private func send(_ message: [String: Any]) {
        guard let data = try? JSONSerialization.data(withJSONObject: message),
              let text = String(data: data, encoding: .utf8) else { return }
        socket?.send(.string(text)) { _ in } // a broken socket surfaces in receive()
    }

    func begin() { seq = 0; send(["op": "begin"]) }
    func end() { send(["op": "end"]) }
    func stop() { send(["op": "stop"]) }
    func home() { send(["op": "home"]) }
    func ready() { send(["op": "ready"]) }
    func grip(_ angle: Int) { send(["op": "grip", "angle": angle]) }

    func pose(_ p: SIMD3<Float>, _ q: simd_quatf, scale: Double, facing: Bool) {
        seq += 1
        let v = q.vector // x, y, z, w
        send(["op": "pose", "seq": seq, "p": [Double(p.x), Double(p.y), Double(p.z)],
              "q": [Double(v.x), Double(v.y), Double(v.z), Double(v.w)], "scale": scale, "facing": facing])
    }
}
