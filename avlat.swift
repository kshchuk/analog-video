// avlat: how long the macOS camera path (UVC driver + AVFoundation) takes to hand a receiver frame to an app.
// For every frame: time the app receives it minus the frame's presentation timestamp, both on the capture
// session's clock. Runs ~6 s (the first second is skipped as warm-up) and prints statistics.
// usage: ./avlat [seconds]
import AVFoundation
import CoreMedia

final class Probe: NSObject, AVCaptureVideoDataOutputSampleBufferDelegate {
    let clock: CMClock
    var delays: [Double] = []
    var arrivals: [Double] = []
    var skipUntil: Double = 0

    init(clock: CMClock) { self.clock = clock }

    func captureOutput(_ output: AVCaptureOutput, didOutput sb: CMSampleBuffer, from connection: AVCaptureConnection) {
        let now = CMTimeGetSeconds(CMClockGetTime(clock))
        let pts = CMTimeGetSeconds(CMSampleBufferGetPresentationTimeStamp(sb))
        if skipUntil == 0 { skipUntil = now + 1 }
        if now < skipUntil { return }
        delays.append((now - pts) * 1000)
        arrivals.append(now)
    }
}

func stats(_ v: [Double]) -> String {
    let s = v.sorted()
    func p(_ q: Double) -> Double { s[min(s.count - 1, Int(Double(s.count) * q))] }
    return String(format: "min %.1f  median %.1f  p90 %.1f  max %.1f ms", s.first!, p(0.5), p(0.9), s.last!)
}

let seconds = CommandLine.arguments.count > 1 ? Double(CommandLine.arguments[1]) ?? 6 : 6
// ask for camera access first: without it the device list comes back empty
if AVCaptureDevice.authorizationStatus(for: .video) != .authorized {
    let sem = DispatchSemaphore(value: 0)
    var granted = false
    AVCaptureDevice.requestAccess(for: .video) { granted = $0; sem.signal() }
    sem.wait()
    if !granted { print("camera access denied (System Settings > Privacy & Security > Camera)"); exit(1) }
}
let devices = AVCaptureDevice.devices(for: .video)
guard let dev = devices.first(where: { $0.localizedName.contains("PC CAMERA") }) else {
    print("receiver not found among: \(devices.map(\.localizedName))"); exit(1)
}
guard let fmt = dev.formats.first(where: {
    let d = CMVideoFormatDescriptionGetDimensions($0.formatDescription); return d.width == 640 && d.height == 480
}) else { print("no 640x480 format"); exit(1) }

let session = AVCaptureSession()
let input = try AVCaptureDeviceInput(device: dev)
session.addInput(input)
try dev.lockForConfiguration()
dev.activeFormat = fmt
dev.unlockForConfiguration()
let out = AVCaptureVideoDataOutput()
out.alwaysDiscardsLateVideoFrames = true
session.addOutput(out)
let probe = Probe(clock: session.synchronizationClock ?? CMClockGetHostTimeClock())
out.setSampleBufferDelegate(probe, queue: DispatchQueue(label: "frames"))

let codec = CMFormatDescriptionGetMediaSubType(fmt.formatDescription)
let fourcc = String((0..<4).map { Character(UnicodeScalar(UInt8((codec >> (24 - 8 * $0)) & 0xff))) })
print("measuring \(dev.localizedName), 640x480 \(fourcc), \(Int(seconds)) s...")
session.startRunning()
Thread.sleep(forTimeInterval: seconds)
session.stopRunning()

guard probe.delays.count > 2 else { print("too few frames (\(probe.delays.count))"); exit(1) }
let span = probe.arrivals.last! - probe.arrivals.first!
print(String(format: "frames %d, %.1f fps", probe.delays.count, Double(probe.delays.count - 1) / span))
print("frame timestamp -> app: " + stats(probe.delays))
