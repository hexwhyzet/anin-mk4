import SwiftUI

/// Maps a finger drag to gripper openness. Relative, so the gripper never jumps to the finger.
struct GripDrag {
    static let threshold: CGFloat = 8
    let start: Double // openness when the finger landed, 0 closed … 1 open
    let travel: CGFloat // points for the full range

    func openness(_ dy: CGFloat) -> Double? {
        guard abs(dy) >= Self.threshold else { return nil }
        let moved = dy - (dy > 0 ? Self.threshold : -Self.threshold)
        return min(1, max(0, start - Double(moved / travel)))
    }
}

/// Big vertical gripper zone for use without looking: up opens, down closes.
struct GripPad: View {
    let angle: Double? // last commanded angle, nil when unknown
    let closed: Int
    let open: Int
    let binary: Bool // only fully open or closed: a swipe up or down, a tap switches
    let enabled: Bool
    let send: (Int) -> Void

    @State private var drag: GripDrag?
    @State private var value: Double? // openness while dragging, then until the server reports the sent angle
    @State private var settle: Task<Void, Never>?
    @State private var sent: (angle: Int, at: Date)?
    @State private var pending: Task<Void, Never>?

    private var known: Double? { angle.map { min(1, max(0, ($0 - Double(closed)) / Double(open - closed))) } }
    private var shown: Double? { value ?? known }

    var body: some View {
        GeometryReader { geo in
            ZStack(alignment: .bottom) {
                RoundedRectangle(cornerRadius: 24).fill(.black.opacity(0.55))
                RoundedRectangle(cornerRadius: 24)
                    .fill(enabled ? .orange : .gray)
                    .frame(height: max(8, geo.size.height * (shown ?? 0)))
                VStack {
                    Text("OPEN")
                    Spacer()
                    if let shown { Text("\(Int((shown * 100).rounded()))%").font(.title2.bold()) }
                    else { Button("Open") { send(open) }.buttonStyle(.borderedProminent).disabled(!enabled) }
                    Spacer()
                    Text("CLOSED")
                }
                .font(.caption.bold()).foregroundStyle(.white).padding(.vertical, 14)
            }
            .contentShape(Rectangle())
            .gesture(
                DragGesture(minimumDistance: 0)
                    .onChanged { g in
                        guard enabled, let known else { return }
                        let d = drag ?? GripDrag(start: shown ?? known, travel: geo.size.height)
                        drag = d
                        if let v = d.openness(g.translation.height) { move(to: binary ? (g.translation.height < 0 ? 1 : 0) : v) }
                    }
                    .onEnded { g in
                        let tapped = drag != nil && abs(g.translation.height) < GripDrag.threshold
                        drag = nil
                        if binary && tapped { release((shown ?? 0) < 0.5 ? 1 : 0) } // a tap toggles
                        else if let value { release(value) }
                    }
            )
        }
        .onChange(of: angle) { _, now in
            if drag == nil, let now, let sent, abs(now - Double(sent.angle)) < 1 { value = nil }
        }
        .sensoryFeedback(.selection, trigger: value.map { Int($0 * 10) })
        .sensoryFeedback(.impact(weight: .heavy), trigger: value == 0 || value == 1) { _, edge in edge }
        .accessibilityElement()
        .accessibilityLabel("Gripper")
        .accessibilityValue(shown.map { "\(Int($0 * 100)) percent open" } ?? "position unknown")
        .accessibilityAdjustableAction { direction in
            guard enabled, let known else { return }
            let step = binary ? 1.0 : 0.1
            release(min(1, max(0, (shown ?? known) + (direction == .increment ? step : -step))))
        }
    }

    private func move(to v: Double) {
        settle?.cancel()
        value = v
        push(v, force: false)
    }

    /// Sends the final position and keeps showing it until the server reports it; after 2 s whatever the server says.
    private func release(_ v: Double) {
        value = v
        push(v, force: true)
        settle?.cancel()
        settle = Task {
            try? await Task.sleep(for: .seconds(2))
            if !Task.isCancelled && drag == nil { value = nil }
        }
    }

    /// At most 5 commands a second; the last position is always sent.
    private func push(_ v: Double, force: Bool) {
        let target = Int((Double(closed) + v * Double(open - closed)).rounded())
        pending?.cancel()
        let wait = 0.2 - Date().timeIntervalSince(sent?.at ?? .distantPast)
        if force || wait <= 0 {
            if sent?.angle != target || force { send(target) }
            sent = (target, Date())
        } else {
            pending = Task {
                try? await Task.sleep(for: .seconds(wait))
                if !Task.isCancelled {
                    send(target)
                    sent = (target, Date())
                }
            }
        }
    }
}
