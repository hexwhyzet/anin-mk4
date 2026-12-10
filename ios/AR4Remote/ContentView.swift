import ARKit
import SwiftUI

struct CameraView: UIViewRepresentable {
    let session: ARSession

    func makeUIView(context: Context) -> ARSCNView {
        let view = ARSCNView()
        view.session = session
        return view
    }

    func updateUIView(_ view: ARSCNView, context: Context) {}
}

struct HoldButton: View {
    let title: String
    let enabled: Bool
    let action: () -> Void
    @State private var pressed = false

    var body: some View {
        Text(title).font(.headline).foregroundStyle(.white)
            .frame(maxWidth: .infinity, minHeight: 52)
            .background(pressed ? .orange : .black.opacity(0.6), in: RoundedRectangle(cornerRadius: 14))
            .opacity(enabled ? 1 : 0.4)
            .onLongPressGesture(minimumDuration: 1) { if enabled { action() } } onPressingChanged: { pressed = $0 && enabled }
            .accessibilityAddTraits(.isButton)
            .accessibilityHint("Hold for one second")
    }
}

struct ContentView: View {
    @Environment(\.scenePhase) private var phase
    @AppStorage("host") private var host = ""
    // shortcut: LAN-only code kept in UserDefaults, move to the Keychain if the port ever leaves the home network
    @AppStorage("code") private var code = ""
    @AppStorage("scale") private var scale = 0.25
    @AppStorage("facing") private var facing = false
    @AppStorage("lefty") private var lefty = false
    @AppStorage("hold") private var hold = false
    @AppStorage("gripBinary") private var gripBinary = false
    @AppStorage("gripMin") private var gripMin = 0 // % of the gripper's travel from the server, closed end
    @AppStorage("gripMax") private var gripMax = 100 // open end
    @State private var client = RemoteClient()
    @State private var tracker = ARTracker()
    @State private var wanted = false // the operator asked for synchronisation
    @State private var confirmed = false // and the server has reported it active since
    @State private var settings = false
    @State private var local: String?

    private var s: RobotState? { client.state }
    private var active: Bool { s?.remote.active ?? false }
    private var idle: Bool { s != nil && !wanted && !active && s?.stopped == false && s?.busy == nil }

    var body: some View {
        ZStack {
            CameraView(session: tracker.session).ignoresSafeArea()
            if active { Rectangle().strokeBorder(.red, lineWidth: 10).ignoresSafeArea().allowsHitTesting(false) }
            VStack(spacing: 32) { // keeps the stop away from the synchronisation button
                VStack(spacing: 12) {
                    status.padding(lefty ? .leading : .trailing, 108) // clear of the gripper zone
                    Spacer()
                    HStack {
                        HoldButton(title: "Home", enabled: idle) { client.home() }
                        HoldButton(title: "Ready pose", enabled: idle) { client.ready() }
                    }
                    sync
                }
                Button {
                    finish()
                    client.stop()
                } label: {
                    Text(s?.stopped == true ? "STOP ACTIVE" : "STOP").font(.largeTitle.bold()).foregroundStyle(.white)
                        .frame(maxWidth: .infinity, minHeight: 84)
                        .background(.red, in: RoundedRectangle(cornerRadius: 20))
                }
            }
            .padding()
            GeometryReader { geo in // the whole screen: from 15 % to 45 % of its height, the gripper and beside it the end zone
                HStack(spacing: 0) {
                    if lefty { gripper }
                    endZone
                    if !lefty { gripper }
                }
                .frame(height: geo.size.height * 0.3)
                .padding(.top, geo.size.height * 0.15)
            }
            .ignoresSafeArea()
        }
        .task {
            tracker.onFrame = { tick() }
            tracker.run()
            client.connect(host: host, code: code)
            if host.isEmpty { settings = true }
            while !Task.isCancelled { // the frames drive tick(); this still ends it when they stop coming

                tick()
                try? await Task.sleep(for: .milliseconds(50))
            }
        }
        .onChange(of: phase) { _, new in
            if new == .active {
                tracker.run()
                if !client.online { client.connect(host: host, code: code) }
            } else {
                finish()
                if new == .background {
                    client.disconnect()
                    tracker.pause()
                }
            }
        }
        .onChange(of: active) { _, on in UIApplication.shared.isIdleTimerDisabled = on }
        .sensoryFeedback(.impact(weight: .heavy), trigger: active)
        .sensoryFeedback(.warning, trigger: s?.remote.clamped ?? false) { _, on in on && active }
        .sheet(isPresented: $settings, onDismiss: { client.connect(host: host, code: code) }) { settingsForm }
    }

    /// Every camera frame and at least at 20 Hz: send the pose while synchronised; stop asking as soon as anything is wrong.
    private func tick() {
        guard wanted else { return }
        if active { confirmed = true } else if confirmed { return finish() } // ended by the server: only a new press resumes
        guard client.online else { return finish("Connection lost") }
        guard let now = tracker.pose() else { return finish("Tracking lost") }
        client.pose(now.p, now.q, scale: scale, facing: facing)
    }

    private func start() {
        local = nil
        guard tracker.tracking else {
            local = "Tracking not ready: move the phone around"
            return
        }
        confirmed = false
        wanted = true
        client.begin()
        Task {
            try? await Task.sleep(for: .seconds(1))
            if wanted && !confirmed { finish() } // refused, the reason comes from the server
        }
    }

    private func finish(_ why: String? = nil) {
        guard wanted else { return }
        wanted = false
        client.end()
        if let why { local = why }
    }

    private var pad: some View {
        let closed = Double(s?.grip.first ?? 0), open = Double(s?.grip.last ?? 1)
        let at = { (percent: Int) in Int((closed + Double(percent) / 100 * (open - closed)).rounded()) }
        return GripPad(angle: s?.gripper, closed: at(gripMin), open: at(gripMax), binary: gripBinary,
                       enabled: s?.nano != nil && s?.stopped == false) { client.grip($0) }
    }

    private var gripper: some View {
        pad.frame(width: 96).padding(.horizontal)
    }

    /// A faint red, from the screen edge to the gripper as high as it: a tap anywhere there ends the synchronisation.
    /// Only while it runs without hold (with hold, letting go ends it); hidden otherwise.
    private var endZone: some View {
        RoundedRectangle(cornerRadius: 24)
            .fill(.red.opacity(wanted && !hold ? 0.18 : 0))
            .frame(maxWidth: .infinity, maxHeight: .infinity)
            .contentShape(Rectangle())
            .onTapGesture { finish() }
            .allowsHitTesting(wanted && !hold)
            .accessibilityElement()
            .accessibilityLabel("Finish sync")
            .accessibilityAddTraits(.isButton)
            .accessibilityHidden(!(wanted && !hold))
    }

    private var sync: some View {
        Text(wanted ? (hold ? "Syncing…" : "■ Finish") : (hold ? "Hold to sync" : "▶ Sync"))
            .font(.title3.bold()).foregroundStyle(.white)
            .frame(maxWidth: .infinity, minHeight: 72)
            .background(wanted ? .red.opacity(0.85) : .green.opacity(0.75), in: RoundedRectangle(cornerRadius: 18))
            .opacity(wanted || idle ? 1 : 0.4)
            .gesture(
                DragGesture(minimumDistance: 0)
                    .onChanged { _ in if hold && !wanted && idle { start() } }
                    .onEnded { _ in
                        if hold || wanted { finish() } else if idle { start() }
                    }
            )
            .accessibilityAddTraits(.isButton)
            .accessibilityAction { if wanted { finish() } else if idle { start() } }
    }

    private var status: some View {
        VStack(alignment: .leading, spacing: 6) {
            HStack {
                dot("Link", client.online)
                dot("Tracking", tracker.tracking)
                dot("Calib.", s?.calibrated ?? false)
                Spacer()
                Button { settings = true } label: { Image(systemName: "gearshape.fill") }
                    .disabled(wanted).accessibilityLabel("Settings")
            }
            if s?.remote.dry == true { Text("DRY RUN: the arm won't move").bold().foregroundStyle(.yellow) }
            if let text = client.error ?? tracker.problem ?? local ?? s?.remote.reason { Text(text).foregroundStyle(.orange) }
            if let j = s?.remote.preview ?? s?.joints {
                Text(j.prefix(6).map { String(format: "%.0f", $0) }.joined(separator: "  ")).monospacedDigit()
            }
            if active, s?.remote.clamped == true { Text("At limit").bold().foregroundStyle(.red) }
        }
        .font(.footnote).foregroundStyle(.white).padding(10)
        .background(.black.opacity(0.55), in: RoundedRectangle(cornerRadius: 14))
    }

    private func dot(_ title: String, _ on: Bool) -> some View {
        Label(title, systemImage: on ? "checkmark.circle.fill" : "xmark.circle").foregroundStyle(on ? .green : .red)
            .labelStyle(.titleAndIcon).lineLimit(1).minimumScaleFactor(0.6)
    }

    private var settingsForm: some View {
        NavigationStack {
            Form {
                Section("Server") {
                    TextField("Address, e.g. 192.168.1.60", text: $host).keyboardType(.URL)
                        .textInputAutocapitalization(.never).autocorrectionDisabled()
                    SecureField("Code from the console's Phone page", text: $code)
                }
                Section("Control") {
                    Picker("Scale", selection: $scale) {
                        Text("3:1").tag(3.0)
                        Text("2:1").tag(2.0)
                        Text("1:1").tag(1.0)
                        Text("1:2").tag(0.5)
                        Text("1:3").tag(1.0 / 3)
                        Text("1:4").tag(0.25)
                    }
                    Toggle("Facing the robot", isOn: $facing)
                    Toggle("Gripper on the left", isOn: $lefty)
                    Toggle("Hold to sync", isOn: $hold)
                }
                Section {
                    Toggle("Open / closed only", isOn: $gripBinary)
                    Stepper("Minimum: \(gripMin)%", value: $gripMin, in: 0...(gripMax - 5), step: 5)
                    Stepper("Maximum: \(gripMax)%", value: $gripMax, in: (gripMin + 5)...100, step: 5)
                } header: {
                    Text("Gripper")
                } footer: {
                    Text("Percentages of the gripper's full travel. In both modes it closes to the minimum and opens to the maximum.")
                }
            }
            .navigationTitle("Settings")
            .toolbar { Button("Done") { settings = false } }
        }
    }
}
