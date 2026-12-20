// standable-host: a minimal OpenVR driver host for Standable's native Linux driver.
//
// Loads driver_standable.so (Standable's Steam "open-beta" branch) without SteamVR,
// answers the host interfaces it asks for, feeds it headset/controller and SlimeVR
// tracker poses, and passes Standable's proxy tracker poses on. See README.md and
// docs/how-it-works.md.
//
// Usage: standable-host [--driver-dir DIR] [--seconds N] [--quiet-poses] [--pose-stdin | --pose-socket PATH] [--y-offset M] [--idle-exit S] [--csv FILE]
//   --pose-socket: live mode, connect to slimevr-wivrn-proxy's link socket (same records both ways;
//     Standable's 8 trackers are sent back as keys 20..27). --seconds 0 = run until stopped.
//   --idle-exit S: exit when no input pose arrived for S seconds (end of a VR session).
//   --status-file PATH: per-key tracking status ("<key> <0|1>" lines, scripts/slimevr-tracker-status.py);
//     a key marked 0, or one without a new pose for 0.5 s, is reported to Standable as lost (invalid pose),
//     so its fallback (estimation) kicks in. The file is ignored when older than 2 s.
//   --floor-file PATH: apply Standable's "Calibrate Floor at Controller" as a shift of all input heights
//     (it would move SteamVR's floor otherwise) and keep it in PATH for the next session.
//   Env: STANDABLE_DIR (instead of --driver-dir), STANDABLE_HMD_SERIAL / _LEFT_SERIAL / _RIGHT_SERIAL.
//   --pose-stdin: read 40-byte pose records on stdin (tools/capture-to-poses.py format)
//     instead of fake poses. --y-offset: added to every input height.
//   DIR defaults to Standable's install dir (the folder with driver.vrdrivermanifest).

#include <openvr/openvr_driver.h>

#include <dlfcn.h>
#include <signal.h>
#include <sys/socket.h>
#include <sys/stat.h>
#include <sys/un.h>
#include <unistd.h>

#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdarg>
#include <cstdio>
#include <cstring>
#include <ctime>
#include <map>
#include <mutex>
#include <string>
#include <thread>
#include <vector>
#include <fstream>

using namespace vr;

// ---------------------------------------------------------------- logging
static std::mutex g_log_mutex;
static auto g_t0 = std::chrono::steady_clock::now();
static bool g_quiet_poses = false;

static void logf(const char *fmt, ...)
{
	std::lock_guard<std::mutex> lock(g_log_mutex);
	double t = std::chrono::duration<double>(std::chrono::steady_clock::now() - g_t0).count();
	fprintf(stdout, "[%8.3f] ", t);
	va_list ap;
	va_start(ap, fmt);
	vfprintf(stdout, fmt, ap);
	va_end(ap);
	fputc('\n', stdout);
	fflush(stdout);
}

static const char *s(const char *p) { return p ? p : "(null)"; }

// ---------------------------------------------------------------- devices
// Index 0 = HMD, 1 = left controller, 2 = right controller (fake feeders, as
// SteamVR orders them). The driver's own devices come after.
struct Device
{
	std::string serial;
	ETrackedDeviceClass cls = TrackedDeviceClass_Invalid;
	ITrackedDeviceServerDriver *driver = nullptr; // null for our feeders
	DriverPose_t pose{};
	bool has_pose = false;
	uint64_t pose_count = 0;
};

static std::mutex g_dev_mutex;
static std::vector<Device> g_devices;

// Input poses from stdin, by stream key (0..2 HMD/controllers, 10.. SlimeVR).
struct InPose
{
	float p[3];
	float q[4]; // x y z w
	bool valid = false;   // ever received
	uint64_t count = 0;
	int64_t t_ns = 0;     // steady clock of the last update
	float v[3] = {0, 0, 0}; // linear velocity (m/s), smoothed from successive poses
	float w[3] = {0, 0, 0}; // angular velocity (rad/s, world axes)
	float off = 0;          // height shift applied to p
};
static std::mutex g_in_mutex;
static InPose g_in[32];
static bool g_pose_stdin = false; // any pose input (stdin or socket)
static std::string g_pose_socket;
static std::mutex g_sock_mutex;
static std::atomic<bool> g_exiting{false};
static std::atomic<int64_t> g_last_input_ns{0};
static double g_idle_exit = 0; // seconds without input poses before exiting (0 = never)
static int g_sock = -1;
static std::atomic<float> g_y_offset{0}; // added to input heights (--y-offset, plus Standable's floor calibration)
// Bed mode: Standable raises SteamVR's floor to the bed; we lower every input by the bed height instead.
static std::atomic<float> g_bed_height{0}; // metres above the floor (BedHeight / settings "Bed Height")
static std::atomic<bool> g_bed_on{false};
static float total_offset() { return g_y_offset.load() - (g_bed_on.load() ? g_bed_height.load() : 0.0f); }
static std::string g_floor_file;          // --floor-file: keeps the floor calibration across sessions
static FILE *g_csv = nullptr;
static std::string g_status_file;
static std::atomic<bool> g_lost[32];        // from the status file
static const int64_t STALE_POSE_NS = 500000000; // no update for this long = lost

// A key's pose is tracking when it has arrived recently and the status file doesn't mark it lost.
static bool tracking(int key, const InPose &ip)
{
	int64_t now = std::chrono::steady_clock::now().time_since_epoch().count();
	return ip.valid && now - ip.t_ns < STALE_POSE_NS && !g_lost[key].load();
}
// Our devices fed from the stream: device index -> stream key.
static std::map<uint32_t, int> g_index_key;

// Property store: container handle = device index + 1.
struct PropValue
{
	PropertyTypeTag_t tag;
	std::vector<uint8_t> data;
};
static std::map<PropertyContainerHandle_t, std::map<ETrackedDeviceProperty, PropValue>> g_props;

static PropertyContainerHandle_t container_of(uint32_t index) { return (PropertyContainerHandle_t)index + 1; }

static void set_prop_string(uint32_t idx, ETrackedDeviceProperty p, const std::string &v)
{
	PropValue pv{k_unStringPropertyTag, std::vector<uint8_t>(v.begin(), v.end())};
	pv.data.push_back(0);
	g_props[container_of(idx)][p] = pv;
}
static void set_prop_i32(uint32_t idx, ETrackedDeviceProperty p, int32_t v)
{
	PropValue pv{k_unInt32PropertyTag, std::vector<uint8_t>(sizeof v)};
	memcpy(pv.data.data(), &v, sizeof v);
	g_props[container_of(idx)][p] = pv;
}

static std::string prop_value_str(const PropValue &pv)
{
	char buf[128];
	switch (pv.tag) {
	case k_unStringPropertyTag: return "\"" + std::string((const char *)pv.data.data()) + "\"";
	case k_unInt32PropertyTag: snprintf(buf, sizeof buf, "%d", *(int32_t *)pv.data.data()); return buf;
	case k_unUint64PropertyTag: snprintf(buf, sizeof buf, "%llu", (unsigned long long)*(uint64_t *)pv.data.data()); return buf;
	case k_unFloatPropertyTag: snprintf(buf, sizeof buf, "%g", *(float *)pv.data.data()); return buf;
	case k_unBoolPropertyTag: return *(bool *)pv.data.data() ? "true" : "false";
	default: snprintf(buf, sizeof buf, "<tag %u, %zu bytes>", pv.tag, pv.data.size()); return buf;
	}
}


// Fake feeder poses: standing at 1.7 m, hands at hip height, gentle sway so
// estimation has motion to work with.
static void quat_to_matrix(const float q[4], const float p[3], HmdMatrix34_t &m)
{
	float x = q[0], y = q[1], z = q[2], w = q[3];
	m.m[0][0] = 1 - 2 * (y * y + z * z); m.m[0][1] = 2 * (x * y - z * w); m.m[0][2] = 2 * (x * z + y * w);
	m.m[1][0] = 2 * (x * y + z * w); m.m[1][1] = 1 - 2 * (x * x + z * z); m.m[1][2] = 2 * (y * z - x * w);
	m.m[2][0] = 2 * (x * z - y * w); m.m[2][1] = 2 * (y * z + x * w); m.m[2][2] = 1 - 2 * (x * x + y * y);
	m.m[0][3] = p[0]; m.m[1][3] = p[1]; m.m[2][3] = p[2];
}

static bool stream_pose(int key, TrackedDevicePose_t &out)
{
	std::lock_guard<std::mutex> lock(g_in_mutex);
	const InPose &ip = g_in[key];
	out = {};
	if (!ip.valid) return false;
	quat_to_matrix(ip.q, ip.p, out.mDeviceToAbsoluteTracking);
	bool ok = tracking(key, ip);
	for (int i = 0; i < 3; i++) { out.vVelocity.v[i] = ip.v[i]; out.vAngularVelocity.v[i] = ip.w[i]; }
	out.eTrackingResult = ok ? TrackingResult_Running_OK : TrackingResult_Running_OutOfRange;
	out.bPoseIsValid = ok;
	out.bDeviceIsConnected = true;
	return true;
}

// Standable's proxies -> link keys 20..27
static int output_key(const std::string &serial)
{
	static const std::map<std::string, int> keys = {{"Hips", 20}, {"Chest", 21}, {"Elbow Left", 22}, {"Elbow Right", 23},
	                                                {"Knee Left", 24}, {"Knee Right", 25}, {"Foot Left", 26}, {"Foot Right", 27}};
	auto it = keys.find(serial);
	return it == keys.end() ? -1 : it->second;
}

static HmdQuaternion_t qmul(const HmdQuaternion_t &a, const HmdQuaternion_t &b)
{
	return {a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z, a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y,
	        a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x, a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w};
}

static void qrot(const HmdQuaternion_t &q, const double v[3], double out[3])
{
	HmdQuaternion_t p{0, v[0], v[1], v[2]};
	HmdQuaternion_t c{q.w, -q.x, -q.y, -q.z};
	HmdQuaternion_t r = qmul(qmul(q, p), c);
	out[0] = r.x; out[1] = r.y; out[2] = r.z;
}

// World pose of a DriverPose_t: WorldFromDriver * pose * DriverFromHead (as SteamVR composes it).
static void world_pose(const DriverPose_t &dp, float pos[3], float rot[4])
{
	double tmp[3], p[3];
	qrot(dp.qRotation, dp.vecDriverFromHeadTranslation, tmp);
	for (int i = 0; i < 3; i++) p[i] = dp.vecPosition[i] + tmp[i];
	qrot(dp.qWorldFromDriverRotation, p, tmp);
	for (int i = 0; i < 3; i++) pos[i] = (float)(tmp[i] + dp.vecWorldFromDriverTranslation[i]);
	HmdQuaternion_t q = qmul(qmul(dp.qWorldFromDriverRotation, dp.qRotation), dp.qDriverFromHeadRotation);
	rot[0] = (float)q.x; rot[1] = (float)q.y; rot[2] = (float)q.z; rot[3] = (float)q.w;
}

// Latest Standable output per link key (20..27), for the periodic summary log.
static std::mutex g_outsum_mutex;
static struct { bool valid; float y; int64_t t_ns; } g_outsum[32];

static void note_output(int key, bool valid, float y)
{
	if (key < 0 || key >= 32) return;
	std::lock_guard<std::mutex> lock(g_outsum_mutex);
	g_outsum[key] = {valid, y, (int64_t)std::chrono::steady_clock::now().time_since_epoch().count()};
}

static void send_output(const std::string &serial, const DriverPose_t &dp)
{
	{
		int k = output_key(serial);
		if (k >= 0) {
			float f[7];
			world_pose(dp, f, f + 3);
			note_output(k, dp.poseIsValid, f[1]);
		}
	}
	if (g_pose_socket.empty() || !dp.poseIsValid) return;
	int key = output_key(serial);
	if (key < 0) return;
	unsigned char rec[40] = {};
	uint64_t t = (uint64_t)std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::steady_clock::now().time_since_epoch()).count();
	float f[7];
	world_pose(dp, f, f + 3);
	f[1] -= total_offset(); // back into the stream's space
	memcpy(rec, &t, 8);
	rec[8] = (unsigned char)key;
	memcpy(rec + 12, f, sizeof f);
	std::lock_guard<std::mutex> lock(g_sock_mutex);
	if (g_sock >= 0) send(g_sock, rec, sizeof rec, MSG_DONTWAIT | MSG_NOSIGNAL);
}

static void store_input(const unsigned char *rec)
{
	int key = rec[8];
	if (key < 0 || key >= 32) return;
	float f[7];
	memcpy(f, rec + 12, sizeof f);
	std::lock_guard<std::mutex> lock(g_in_mutex);
	InPose &ip = g_in[key];
	int64_t now = std::chrono::steady_clock::now().time_since_epoch().count();
	float off = total_offset();
	float np[3] = {f[0], f[1] + off, f[2]};
	// Velocities: SteamVR drivers report them and Standable uses them (double tap, seat
	// estimation, prediction); the stream has none, so derive them from successive poses.
	double dt = (now - ip.t_ns) / 1e9;
	if (ip.valid && dt > 0.002 && dt < 0.2) {
		const float a = 0.35f; // smoothing
		float prev[3] = {ip.p[0], ip.p[1] - ip.off, ip.p[2]}, raw[3] = {f[0], f[1], f[2]};
		for (int i = 0; i < 3; i++) ip.v[i] += a * ((float)((raw[i] - prev[i]) / dt) - ip.v[i]);
		// dq = q_new * conj(q_old) -> axis * angle
		float ax = ip.q[0], ay = ip.q[1], az = ip.q[2], aw = ip.q[3];
		float bx = f[3], by = f[4], bz = f[5], bw = f[6];
		float cw = bw * aw + bx * ax + by * ay + bz * az;
		float cx = -bw * ax + bx * aw - by * az + bz * ay;
		float cy = -bw * ay + by * aw - bz * ax + bx * az;
		float cz = -bw * az + bz * aw - bx * ay + by * ax;
		if (cw < 0) { cw = -cw; cx = -cx; cy = -cy; cz = -cz; }
		float sn = std::sqrt(cx * cx + cy * cy + cz * cz);
		float ang = 2 * std::atan2(sn, cw);
		float k = sn > 1e-6f ? ang / sn / (float)dt : 2.0f / (float)dt;
		float wn[3] = {cx * k, cy * k, cz * k};
		for (int i = 0; i < 3; i++) ip.w[i] += a * (wn[i] - ip.w[i]);
	} else {
		for (int i = 0; i < 3; i++) ip.v[i] = ip.w[i] = 0;
	}
	ip.p[0] = np[0]; ip.p[1] = np[1]; ip.p[2] = np[2];
	ip.off = off;
	ip.q[0] = f[3]; ip.q[1] = f[4]; ip.q[2] = f[5]; ip.q[3] = f[6];
	ip.valid = true;
	ip.count++;
	ip.t_ns = now;
	g_last_input_ns = std::chrono::steady_clock::now().time_since_epoch().count();
}

static bool read_full(int fd, unsigned char *buf, size_t n)
{
	size_t got = 0;
	while (got < n) {
		ssize_t r = recv(fd, buf + got, n - got, 0);
		if (r <= 0) return false;
		got += (size_t)r;
	}
	return true;
}

static void socket_loop()
{
	bool warned = false;
	while (!g_exiting) {
		int fd = socket(AF_UNIX, SOCK_STREAM | SOCK_CLOEXEC, 0);
		sockaddr_un addr{};
		addr.sun_family = AF_UNIX;
		snprintf(addr.sun_path, sizeof addr.sun_path, "%s", g_pose_socket.c_str());
		if (connect(fd, (sockaddr *)&addr, sizeof addr) != 0) {
			if (!warned) logf("pose socket %s: not available yet, retrying", g_pose_socket.c_str());
			warned = true;
			close(fd);
			std::this_thread::sleep_for(std::chrono::milliseconds(500));
			continue;
		}
		warned = false;
		logf("pose socket: connected to %s", g_pose_socket.c_str());
		{
			std::lock_guard<std::mutex> lock(g_sock_mutex);
			g_sock = fd;
		}
		unsigned char rec[40];
		while (!g_exiting && read_full(fd, rec, sizeof rec)) store_input(rec);
		{
			std::lock_guard<std::mutex> lock(g_sock_mutex);
			g_sock = -1;
		}
		close(fd);
		{
			std::lock_guard<std::mutex> lock(g_in_mutex);
			for (auto &ip : g_in) ip.valid = false;
		}
		logf("pose socket: disconnected");
		std::this_thread::sleep_for(std::chrono::milliseconds(500));
	}
}

static void status_loop()
{
	bool had[32] = {};
	while (!g_exiting) {
		bool lost[32] = {};
		struct stat st{};
		if (stat(g_status_file.c_str(), &st) == 0 && time(nullptr) - st.st_mtime <= 2) {
			std::ifstream f(g_status_file);
			int key, ok;
			while (f >> key >> ok)
				if (key >= 0 && key < 32) lost[key] = !ok;
		}
		for (int k = 0; k < 32; k++) {
			if (lost[k] != had[k]) logf("status: key %d %s", k, lost[k] ? "lost (SlimeVR tracker off)" : "tracking again");
			had[k] = lost[k];
			g_lost[k] = lost[k];
		}
		std::this_thread::sleep_for(std::chrono::milliseconds(100));
	}
}

static void fake_pose(uint32_t idx, double t, TrackedDevicePose_t &out)
{
	if (g_pose_stdin) {
		auto it = g_index_key.find(idx);
		if (it != g_index_key.end()) stream_pose(it->second, out);
		else out = {};
		return;
	}
	double sway = 0.05 * sin(t * 1.3);
	double x = 0, y = 1.7, z = 0;
	if (idx == 1) { x = -0.25; y = 1.0; z = -0.1; }
	if (idx == 2) { x = 0.25; y = 1.0; z = -0.1; }
	x += sway;
	HmdMatrix34_t m{};
	m.m[0][0] = m.m[1][1] = m.m[2][2] = 1;
	m.m[0][3] = (float)x;
	m.m[1][3] = (float)y;
	m.m[2][3] = (float)z;
	out = {};
	out.mDeviceToAbsoluteTracking = m;
	out.eTrackingResult = TrackingResult_Running_OK;
	out.bPoseIsValid = true;
	out.bDeviceIsConnected = true;
}

// ---------------------------------------------------------------- interfaces
class ServerDriverHost : public IVRServerDriverHost
{
public:
	bool TrackedDeviceAdded(const char *serial, ETrackedDeviceClass cls, ITrackedDeviceServerDriver *drv) override
	{
		uint32_t idx;
		{
			std::lock_guard<std::mutex> lock(g_dev_mutex);
			idx = (uint32_t)g_devices.size();
			Device d;
			d.serial = s(serial);
			d.cls = cls;
			d.driver = drv;
			g_devices.push_back(d);
			set_prop_string(idx, Prop_SerialNumber_String, d.serial);
			set_prop_i32(idx, Prop_DeviceClass_Int32, cls);
		}
		logf("TrackedDeviceAdded serial=\"%s\" class=%d -> index %u", s(serial), cls, idx);
		if (drv) {
			EVRInitError e = drv->Activate(idx);
			logf("  Activate(%u) -> %d", idx, e);
		}
		return true;
	}
	void TrackedDevicePoseUpdated(uint32_t which, const DriverPose_t &pose, uint32_t size) override
	{
		std::lock_guard<std::mutex> lock(g_dev_mutex);
		if (which >= g_devices.size()) {
			logf("TrackedDevicePoseUpdated: unknown device %u", which);
			return;
		}
		Device &d = g_devices[which];
		d.pose = pose;
		d.has_pose = true;
		if (!g_quiet_poses && (d.pose_count % 90) == 0)
			logf("pose %u \"%s\" valid=%d result=%d pos=(%.3f %.3f %.3f) [size %u]", which, d.serial.c_str(),
			     pose.poseIsValid, pose.result, pose.vecPosition[0], pose.vecPosition[1], pose.vecPosition[2], size);
		d.pose_count++;
		send_output(d.serial, pose);
		if (g_csv) {
			double t = std::chrono::duration<double>(std::chrono::steady_clock::now() - g_t0).count();
			fprintf(g_csv, "%.4f,%u,%s,%d,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f\n", t, which, d.serial.c_str(), pose.poseIsValid,
			        pose.vecPosition[0], pose.vecPosition[1], pose.vecPosition[2], pose.qRotation.w, pose.qRotation.x,
			        pose.qRotation.y, pose.qRotation.z);
		}
	}
	void VsyncEvent(double off) override { logf("VsyncEvent %f", off); }
	void VendorSpecificEvent(uint32_t which, EVREventType type, const VREvent_Data_t &, double off) override
	{
		logf("VendorSpecificEvent device=%u type=%d offset=%f", which, type, off);
	}
	bool IsExiting() override { return g_exiting.load(); }
	bool PollNextEvent(VREvent_t *, uint32_t) override { return false; }
	void GetRawTrackedDevicePoses(float predict, TrackedDevicePose_t *arr, uint32_t count) override
	{
		static uint64_t calls = 0;
		if ((calls++ % 900) == 0)
			logf("GetRawTrackedDevicePoses predict=%.4f count=%u (call #%llu)", predict, count, (unsigned long long)calls);
		double t = std::chrono::duration<double>(std::chrono::steady_clock::now() - g_t0).count();
		std::lock_guard<std::mutex> lock(g_dev_mutex);
		for (uint32_t i = 0; i < count; i++) {
			arr[i] = {};
			if (i < 3 || g_index_key.count(i)) {
				fake_pose(i, t, arr[i]);
			} else if (i < g_devices.size() && g_devices[i].has_pose) {
				const DriverPose_t &p = g_devices[i].pose;
				arr[i].bPoseIsValid = p.poseIsValid;
				arr[i].bDeviceIsConnected = p.deviceIsConnected;
				arr[i].eTrackingResult = p.result;
				arr[i].mDeviceToAbsoluteTracking.m[0][0] = arr[i].mDeviceToAbsoluteTracking.m[1][1] =
				    arr[i].mDeviceToAbsoluteTracking.m[2][2] = 1;
				arr[i].mDeviceToAbsoluteTracking.m[0][3] = (float)p.vecPosition[0];
				arr[i].mDeviceToAbsoluteTracking.m[1][3] = (float)p.vecPosition[1];
				arr[i].mDeviceToAbsoluteTracking.m[2][3] = (float)p.vecPosition[2];
			}
		}
	}
	void RequestRestart(const char *reason, const char *exe, const char *args, const char *dir) override
	{
		logf("RequestRestart reason=\"%s\" exe=\"%s\" args=\"%s\" dir=\"%s\"", s(reason), s(exe), s(args), s(dir));
	}
	uint32_t GetFrameTimings(Compositor_FrameTiming *, uint32_t n) override
	{
		logf("GetFrameTimings n=%u", n);
		return 0;
	}
	void SetDisplayEyeToHead(uint32_t which, const HmdMatrix34_t &, const HmdMatrix34_t &) override
	{
		logf("SetDisplayEyeToHead %u", which);
	}
	void SetDisplayProjectionRaw(uint32_t which, const HmdRect2_t &, const HmdRect2_t &) override
	{
		logf("SetDisplayProjectionRaw %u", which);
	}
	void SetRecommendedRenderTargetSize(uint32_t which, uint32_t w, uint32_t h) override
	{
		logf("SetRecommendedRenderTargetSize %u %ux%u", which, w, h);
	}
};

class Settings final : public IVRSettings
{
	std::map<std::string, std::string> m_strings;
	std::map<std::string, double> m_numbers;
	static std::string key(const char *sec, const char *k) { return std::string(s(sec)) + "/" + s(k); }
	static void ok(EVRSettingsError *e) { if (e) *e = VRSettingsError_None; }

public:
	Settings()
	{
		// From resources/settings/default.vrsettings
		m_numbers["driver_standable/enable"] = 1;
	}
	const char *GetSettingsErrorNameFromEnum(EVRSettingsError e) override { return e == VRSettingsError_None ? "None" : "Error"; }
	void SetBool(const char *sec, const char *k, bool v, EVRSettingsError *e) override
	{
		logf("Settings.SetBool %s = %d", key(sec, k).c_str(), v);
		m_numbers[key(sec, k)] = v;
		ok(e);
	}
	void SetInt32(const char *sec, const char *k, int32_t v, EVRSettingsError *e) override
	{
		logf("Settings.SetInt32 %s = %d", key(sec, k).c_str(), v);
		m_numbers[key(sec, k)] = v;
		ok(e);
	}
	void SetFloat(const char *sec, const char *k, float v, EVRSettingsError *e) override
	{
		logf("Settings.SetFloat %s = %g", key(sec, k).c_str(), v);
		m_numbers[key(sec, k)] = v;
		ok(e);
	}
	void SetString(const char *sec, const char *k, const char *v, EVRSettingsError *e) override
	{
		logf("Settings.SetString %s = \"%s\"", key(sec, k).c_str(), s(v));
		m_strings[key(sec, k)] = s(v);
		ok(e);
	}
	template <typename T> T get_num(const char *what, const char *sec, const char *k, EVRSettingsError *e)
	{
		auto it = m_numbers.find(key(sec, k));
		bool found = it != m_numbers.end();
		logf("Settings.%s %s -> %s", what, key(sec, k).c_str(), found ? std::to_string(it->second).c_str() : "(unset)");
		if (e) *e = found ? VRSettingsError_None : VRSettingsError_UnsetSettingHasNoDefault;
		return found ? (T)it->second : T{};
	}
	bool GetBool(const char *sec, const char *k, EVRSettingsError *e) override { return get_num<bool>("GetBool", sec, k, e); }
	int32_t GetInt32(const char *sec, const char *k, EVRSettingsError *e) override { return get_num<int32_t>("GetInt32", sec, k, e); }
	float GetFloat(const char *sec, const char *k, EVRSettingsError *e) override { return get_num<float>("GetFloat", sec, k, e); }
	void GetString(const char *sec, const char *k, char *out, uint32_t len, EVRSettingsError *e) override
	{
		auto it = m_strings.find(key(sec, k));
		bool found = it != m_strings.end();
		logf("Settings.GetString %s -> %s", key(sec, k).c_str(), found ? it->second.c_str() : "(unset)");
		if (out && len) snprintf(out, len, "%s", found ? it->second.c_str() : "");
		if (e) *e = found ? VRSettingsError_None : VRSettingsError_UnsetSettingHasNoDefault;
	}
	void RemoveSection(const char *sec, EVRSettingsError *e) override
	{
		logf("Settings.RemoveSection %s", s(sec));
		ok(e);
	}
	void RemoveKeyInSection(const char *sec, const char *k, EVRSettingsError *e) override
	{
		logf("Settings.RemoveKeyInSection %s", key(sec, k).c_str());
		ok(e);
	}
};

class Properties final : public IVRProperties
{
public:
	// Each (container, property) read is logged once: Standable polls some every frame (1 GB of log in 2 h).
	std::map<std::pair<PropertyContainerHandle_t, int>, bool> logged;
	ETrackedPropertyError ReadPropertyBatch(PropertyContainerHandle_t h, PropertyRead_t *batch, uint32_t n) override
	{
		std::lock_guard<std::mutex> lock(g_dev_mutex);
		auto &store = g_props[h];
		for (uint32_t i = 0; i < n; i++) {
			PropertyRead_t &r = batch[i];
			bool first = !logged[{h, (int)r.prop}];
			logged[{h, (int)r.prop}] = true;
			auto it = store.find(r.prop);
			if (it == store.end()) {
				r.eError = TrackedProp_UnknownProperty;
				r.unTag = k_unInvalidPropertyTag;
				r.unRequiredBufferSize = 0;
				if (first) logf("Props.Read container=%llu prop=%d -> unknown", (unsigned long long)h, r.prop);
				continue;
			}
			const PropValue &pv = it->second;
			r.unTag = pv.tag;
			r.unRequiredBufferSize = (uint32_t)pv.data.size();
			if (r.unBufferSize < pv.data.size()) {
				r.eError = TrackedProp_BufferTooSmall;
			} else {
				memcpy(r.pvBuffer, pv.data.data(), pv.data.size());
				r.eError = TrackedProp_Success;
			}
			if (first) logf("Props.Read container=%llu prop=%d -> %s", (unsigned long long)h, r.prop, prop_value_str(pv).c_str());
		}
		return TrackedProp_Success;
	}
	ETrackedPropertyError WritePropertyBatch(PropertyContainerHandle_t h, PropertyWrite_t *batch, uint32_t n) override
	{
		std::lock_guard<std::mutex> lock(g_dev_mutex);
		auto &store = g_props[h];
		for (uint32_t i = 0; i < n; i++) {
			PropertyWrite_t &w = batch[i];
			w.eError = TrackedProp_Success;
			if (w.writeType == PropertyWrite_Set) {
				PropValue pv{w.unTag, std::vector<uint8_t>((uint8_t *)w.pvBuffer, (uint8_t *)w.pvBuffer + w.unBufferSize)};
				logf("Props.Write container=%llu prop=%d = %s", (unsigned long long)h, w.prop, prop_value_str(pv).c_str());
				store[w.prop] = pv;
			} else if (w.writeType == PropertyWrite_Erase) {
				logf("Props.Erase container=%llu prop=%d", (unsigned long long)h, w.prop);
				store.erase(w.prop);
			} else {
				logf("Props.SetError container=%llu prop=%d err=%d", (unsigned long long)h, w.prop, w.eSetError);
			}
		}
		return TrackedProp_Success;
	}
	const char *GetPropErrorNameFromEnum(ETrackedPropertyError e) override { return e == TrackedProp_Success ? "Success" : "Error"; }
	PropertyContainerHandle_t TrackedDeviceToPropertyContainer(TrackedDeviceIndex_t idx) override
	{
		static bool seen[k_unMaxTrackedDeviceCount];
		if (idx < k_unMaxTrackedDeviceCount && !seen[idx]) {
			seen[idx] = true;
			logf("Props.TrackedDeviceToPropertyContainer %u", idx);
		}
		return container_of(idx);
	}
};

class DriverLog final : public IVRDriverLog
{
public:
	void Log(const char *msg) override
	{
		std::string m = s(msg);
		while (!m.empty() && (m.back() == '\n' || m.back() == '\r')) m.pop_back();
		logf("driver log: %s", m.c_str());
		// "Calibrate Floor at Controller": Standable measures the floor from the controller
		// in our (already shifted) space and would apply it by moving SteamVR's floor, which
		// doesn't exist here. Apply it ourselves by shifting every input height instead; the
		// value is relative to the current shift, so it accumulates (a re-calibration reads ~0).
		if (m.find("Sent: UsingBED") != std::string::npos && !g_bed_on.load()) {
			g_bed_on = true;
			logf("bed: on, input heights lowered by the bed height %.2f m", g_bed_height.load());
		} else if (m.find("Sent: UsingFLOOR") != std::string::npos && g_bed_on.load()) {
			g_bed_on = false;
			logf("bed: off");
		}
		static const std::string btag = "Sent: BedHeight\n";
		auto bat = m.find(btag);
		if (bat != std::string::npos) {
			// measured from the controller in our space: relative to the bed while bed mode is on
			double cm = atof(m.c_str() + bat + btag.size());
			float h = (float)(cm / 100.0) + (g_bed_on.load() ? g_bed_height.load() : 0.0f);
			if (h > 0.05f && h < 1.5f) {
				g_bed_height = h;
				logf("bed: height %.2f m", h);
			} else {
				logf("bed: ignoring implausible height %.2f m", h);
			}
		}
		static const std::string tag = "Sent: FloorOffset\n";
		auto at = m.find(tag);
		if (at != std::string::npos && !g_floor_file.empty()) {
			double cm = atof(m.c_str() + at + tag.size());
			if (std::fabs(cm) > 150) {
				logf("floor: ignoring implausible offset %.1f cm", cm);
			} else {
				float total = g_y_offset.load() + (float)(cm / 100.0);
				g_y_offset = total;
				if (FILE *f = fopen(g_floor_file.c_str(), "w")) {
					fprintf(f, "%.4f\n", total);
					fclose(f);
				}
				logf("floor: calibrated %.1f cm, input heights now shifted by %.3f m (saved to %s)", cm, total, g_floor_file.c_str());
			}
		}
	}
};

class DriverInput final : public IVRDriverInput
{
	uint64_t m_next = 1;

public:
	EVRInputError CreateBooleanComponent(PropertyContainerHandle_t c, const char *name, VRInputComponentHandle_t *h) override
	{
		*h = m_next++;
		logf("Input.CreateBoolean container=%llu %s -> %llu", (unsigned long long)c, s(name), (unsigned long long)*h);
		return VRInputError_None;
	}
	EVRInputError UpdateBooleanComponent(VRInputComponentHandle_t, bool, double) override { return VRInputError_None; }
	EVRInputError CreateScalarComponent(PropertyContainerHandle_t c, const char *name, VRInputComponentHandle_t *h, EVRScalarType, EVRScalarUnits) override
	{
		*h = m_next++;
		logf("Input.CreateScalar container=%llu %s -> %llu", (unsigned long long)c, s(name), (unsigned long long)*h);
		return VRInputError_None;
	}
	EVRInputError UpdateScalarComponent(VRInputComponentHandle_t, float, double) override { return VRInputError_None; }
	EVRInputError CreateHapticComponent(PropertyContainerHandle_t c, const char *name, VRInputComponentHandle_t *h) override
	{
		*h = m_next++;
		logf("Input.CreateHaptic container=%llu %s", (unsigned long long)c, s(name));
		return VRInputError_None;
	}
	EVRInputError CreateSkeletonComponent(PropertyContainerHandle_t c, const char *name, const char *, const char *, EVRSkeletalTrackingLevel, const VRBoneTransform_t *, uint32_t, VRInputComponentHandle_t *h) override
	{
		*h = m_next++;
		logf("Input.CreateSkeleton container=%llu %s", (unsigned long long)c, s(name));
		return VRInputError_None;
	}
	EVRInputError UpdateSkeletonComponent(VRInputComponentHandle_t, EVRSkeletalMotionRange, const VRBoneTransform_t *, uint32_t) override { return VRInputError_None; }
	EVRInputError CreatePoseComponent(PropertyContainerHandle_t c, const char *name, VRInputComponentHandle_t *h) override
	{
		*h = m_next++;
		logf("Input.CreatePose container=%llu %s", (unsigned long long)c, s(name));
		return VRInputError_None;
	}
	EVRInputError UpdatePoseComponent(VRInputComponentHandle_t, const HmdMatrix34_t *, double) override { return VRInputError_None; }
	EVRInputError CreateEyeTrackingComponent(PropertyContainerHandle_t c, const char *name, VRInputComponentHandle_t *h) override
	{
		*h = m_next++;
		logf("Input.CreateEyeTracking container=%llu %s", (unsigned long long)c, s(name));
		return VRInputError_None;
	}
	EVRInputError UpdateEyeTrackingComponent(VRInputComponentHandle_t, const VREyeTrackingData_t *, double) override { return VRInputError_None; }
};

static std::string g_driver_dir;

class Resources final : public IVRResources
{
public:
	uint32_t LoadSharedResource(const char *name, char *buf, uint32_t len) override
	{
		logf("Resources.LoadSharedResource %s (not served)", s(name));
		if (buf && len) buf[0] = 0;
		return 0;
	}
	uint32_t GetResourceFullPath(const char *name, const char *dir, char *out, uint32_t len) override
	{
		std::string n = s(name), path;
		const std::string prefix = "{standable}";
		if (n.rfind(prefix, 0) == 0)
			path = g_driver_dir + "/resources" + n.substr(prefix.size());
		else
			path = g_driver_dir + "/resources/" + s(dir) + "/" + n;
		logf("Resources.GetResourceFullPath %s dir=%s -> %s", n.c_str(), s(dir), path.c_str());
		if (out && len) snprintf(out, len, "%s", path.c_str());
		return (uint32_t)path.size() + 1;
	}
};

class DriverManager final : public IVRDriverManager
{
public:
	uint32_t GetDriverCount() const override { return 1; }
	uint32_t GetDriverName(DriverId_t id, char *out, uint32_t len) override
	{
		logf("DriverManager.GetDriverName %u", id);
		const char *n = id == 0 ? "standable" : "";
		if (out && len) snprintf(out, len, "%s", n);
		return (uint32_t)strlen(n) + 1;
	}
	DriverHandle_t GetDriverHandle(const char *name) override
	{
		logf("DriverManager.GetDriverHandle %s", s(name));
		return 1;
	}
	bool IsEnabled(DriverId_t) const override { return true; }
};

static ServerDriverHost g_host;
static Settings g_settings;
static Properties g_properties;
static DriverLog g_log;
static DriverInput g_input;
static Resources g_resources;
static DriverManager g_drivermanager;

class DriverContext final : public IVRDriverContext
{
public:
	void *GetGenericInterface(const char *version, EVRInitError *err) override
	{
		std::string v = s(version);
		void *r = nullptr;
		if (v == IVRServerDriverHost_Version) r = static_cast<IVRServerDriverHost *>(&g_host);
		else if (v == IVRSettings_Version) r = static_cast<IVRSettings *>(&g_settings);
		else if (v == IVRProperties_Version) r = static_cast<IVRProperties *>(&g_properties);
		else if (v == IVRDriverLog_Version) r = static_cast<IVRDriverLog *>(&g_log);
		else if (v == IVRDriverInput_Version) r = static_cast<IVRDriverInput *>(&g_input);
		else if (v == IVRResources_Version) r = static_cast<IVRResources *>(&g_resources);
		else if (v == IVRDriverManager_Version) r = static_cast<IVRDriverManager *>(&g_drivermanager);
		logf("GetGenericInterface %s -> %s", v.c_str(), r ? "served" : "NOT SERVED");
		if (err) *err = r ? VRInitError_None : VRInitError_Init_InterfaceNotFound;
		return r;
	}
	DriverHandle_t GetDriverHandle() override { return 1; }
};

static DriverContext g_context;

// ---------------------------------------------------------------- main
static void on_signal(int) { g_exiting = true; }

// Standable's install folder (the one with driver.vrdrivermanifest): --driver-dir or $STANDABLE_DIR.
static std::string default_driver_dir()
{
	const char *e = getenv("STANDABLE_DIR");
	return e ? e : "";
}

static std::string env_or(const char *name, const char *fallback)
{
	const char *e = getenv(name);
	return (e && *e) ? e : fallback;
}

int main(int argc, char **argv)
{
	g_driver_dir = default_driver_dir();
	double seconds = 20;
	for (int i = 1; i < argc; i++) {
		std::string a = argv[i];
		if (a == "--driver-dir" && i + 1 < argc) g_driver_dir = argv[++i];
		else if (a == "--seconds" && i + 1 < argc) seconds = atof(argv[++i]);
		else if (a == "--quiet-poses") g_quiet_poses = true;
		else if (a == "--pose-stdin") g_pose_stdin = true;
		else if (a == "--pose-socket" && i + 1 < argc) { g_pose_socket = argv[++i]; g_pose_stdin = true; }
		else if (a == "--y-offset" && i + 1 < argc) g_y_offset = (float)atof(argv[++i]);
		else if (a == "--idle-exit" && i + 1 < argc) g_idle_exit = atof(argv[++i]);
		else if (a == "--status-file" && i + 1 < argc) g_status_file = argv[++i];
		else if (a == "--floor-file" && i + 1 < argc) g_floor_file = argv[++i];
		else if (a == "--csv" && i + 1 < argc) {
			g_csv = fopen(argv[++i], "w");
			if (g_csv) fprintf(g_csv, "t,index,serial,valid,px,py,pz,qw,qx,qy,qz\n");
		}
		else {
			fprintf(stderr, "usage: %s [--driver-dir DIR] [--seconds N] [--quiet-poses] [--pose-stdin | --pose-socket PATH] [--y-offset M] [--idle-exit S] [--status-file PATH] [--floor-file PATH] [--csv FILE]\n", argv[0]);
			return 2;
		}
	}
	if (!g_floor_file.empty()) {
		if (FILE *f = fopen(g_floor_file.c_str(), "r")) {
			float v = 0;
			if (fscanf(f, "%f", &v) == 1 && std::fabs(v) < 1.5f) g_y_offset = g_y_offset.load() + v;
			fclose(f);
		}
		logf("floor: input heights shifted by %.3f m (%s)", g_y_offset.load(), g_floor_file.c_str());
	}
	{
		std::ifstream f(g_driver_dir + "/saves/settings.json");
		std::string js((std::istreambuf_iterator<char>(f)), std::istreambuf_iterator<char>());
		auto at = js.find("\"Bed Height\":");
		if (at != std::string::npos) {
			float h = (float)atof(js.c_str() + at + 13) / 100.0f;
			if (h > 0.05f && h < 1.5f) g_bed_height = h;
		}
		logf("bed: height %.2f m from settings", g_bed_height.load());
	}
	signal(SIGINT, on_signal);
	signal(SIGTERM, on_signal);

	// Feeder devices 0..2, as SteamVR would have them.
	{
		// Serials Standable sees for the headset and controllers. Override them with the
		// serials your devices had under SteamVR to reuse Standable's saved Device Manager
		// entries and offsets (saves/dm_devices.json).
		std::string serial_store[3] = {env_or("STANDABLE_HMD_SERIAL", "WiVRn HMD"),
		                               env_or("STANDABLE_LEFT_SERIAL", "WiVRn Left Controller"),
		                               env_or("STANDABLE_RIGHT_SERIAL", "WiVRn Right Controller")};
		const char *serials[3] = {serial_store[0].c_str(), serial_store[1].c_str(), serial_store[2].c_str()};
		ETrackedDeviceClass classes[3] = {TrackedDeviceClass_HMD, TrackedDeviceClass_Controller, TrackedDeviceClass_Controller};
		for (uint32_t i = 0; i < 3; i++) {
			Device d;
			d.serial = serials[i];
			d.cls = classes[i];
			g_devices.push_back(d);
			set_prop_string(i, Prop_SerialNumber_String, d.serial);
			set_prop_i32(i, Prop_DeviceClass_Int32, d.cls);
			set_prop_string(i, Prop_ManufacturerName_String, "WiVRn");
			set_prop_string(i, Prop_TrackingSystemName_String, "wivrn");
			set_prop_string(i, Prop_ModelNumber_String, i == 0 ? "Quest" : "Quest controller");
			if (i == 1) set_prop_i32(i, Prop_ControllerRoleHint_Int32, TrackedControllerRole_LeftHand);
			if (i == 2) set_prop_i32(i, Prop_ControllerRoleHint_Int32, TrackedControllerRole_RightHand);
			g_index_key[i] = (int)i;
		}
	}
	// SlimeVR's trackers, named as SlimeVR's SteamVR driver names them.
	if (g_pose_stdin) {
		struct { int key; const char *serial; } slime[] = {
		    {10, "human://WAIST"}, {11, "human://CHEST"}, {12, "human://LEFT_KNEE"}, {13, "human://RIGHT_KNEE"},
		    {14, "human://LEFT_FOOT"}, {15, "human://RIGHT_FOOT"}, {16, "human://LEFT_ELBOW"}, {17, "human://RIGHT_ELBOW"}};
		for (auto &sl : slime) {
			uint32_t i = (uint32_t)g_devices.size();
			Device d;
			d.serial = sl.serial;
			d.cls = TrackedDeviceClass_GenericTracker;
			g_devices.push_back(d);
			set_prop_string(i, Prop_SerialNumber_String, d.serial);
			set_prop_i32(i, Prop_DeviceClass_Int32, d.cls);
			set_prop_string(i, Prop_ManufacturerName_String, "SlimeVR");
			set_prop_string(i, Prop_TrackingSystemName_String, "slimevr");
			set_prop_string(i, Prop_ModelNumber_String, "SlimeVR Virtual Tracker");
			g_index_key[i] = sl.key;
			logf("input device %u \"%s\" <- stream key %d", i, sl.serial, sl.key);
		}
		if (!g_status_file.empty()) std::thread(status_loop).detach();
		if (!g_pose_socket.empty()) {
			std::thread(socket_loop).detach();
		} else {
			std::thread([] {
				unsigned char rec[40];
				while (fread(rec, sizeof rec, 1, stdin) == 1) store_input(rec);
				logf("pose stream ended");
			}).detach();
		}
	}

	// Standable scans for devices once, ~3 s after Init, so start it only when the
	// headset and both controllers have poses (WiVRn may connect after us).
	if (g_pose_stdin) {
		logf("waiting for headset and controller poses before starting Standable");
		auto wait_start = std::chrono::steady_clock::now();
		int last_report = 0;
		while (!g_exiting) {
			bool ready;
			{
				std::lock_guard<std::mutex> lock(g_in_mutex);
				ready = g_in[0].valid && g_in[1].valid && g_in[2].valid;
			}
			if (ready) break;
			int waited = (int)std::chrono::duration<double>(std::chrono::steady_clock::now() - wait_start).count();
			if (waited / 30 > last_report) {
				last_report = waited / 30;
				std::lock_guard<std::mutex> lock(g_in_mutex);
				logf("still waiting (%d s): hmd=%d left=%d right=%d", waited, g_in[0].valid, g_in[1].valid, g_in[2].valid);
			}
			std::this_thread::sleep_for(std::chrono::milliseconds(100));
		}
		if (g_exiting) return 0;
		// a moment for the SlimeVR trackers to arrive too
		std::this_thread::sleep_for(std::chrono::milliseconds(500));
		logf("poses present, starting Standable");
	}

	if (g_driver_dir.empty()) {
		logf("no Standable folder: pass --driver-dir or set STANDABLE_DIR");
		return 2;
	}
	std::string so = g_driver_dir + "/bin/linux64/driver_standable.so";
	logf("loading %s", so.c_str());
	void *lib = dlopen(so.c_str(), RTLD_NOW | RTLD_LOCAL);
	if (!lib) {
		logf("dlopen failed: %s", dlerror());
		return 1;
	}
	auto factory = (void *(*)(const char *, int *))dlsym(lib, "HmdDriverFactory");
	if (!factory) {
		logf("no HmdDriverFactory");
		return 1;
	}
	int ferr = 0;
	auto *provider = (IServerTrackedDeviceProvider *)factory(IServerTrackedDeviceProvider_Version, &ferr);
	logf("HmdDriverFactory(%s) -> %p err=%d", IServerTrackedDeviceProvider_Version, (void *)provider, ferr);
	if (!provider) return 1;

	const char *const *versions = provider->GetInterfaceVersions();
	for (int i = 0; versions && versions[i]; i++) logf("driver built against %s", versions[i]);

	EVRInitError ie = provider->Init(&g_context);
	logf("Init -> %d", ie);
	if (ie != VRInitError_None) return 1;

	auto start = std::chrono::steady_clock::now();
	auto next = start;
	uint64_t frames = 0;
	while (!g_exiting && (seconds <= 0 || std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count() < seconds)) {
		if (g_pose_stdin) {
			// Volatile pointer: forces a real virtual call, so the driver's vtable detour sees it.
			IVRServerDriverHost *volatile hostp = &g_host;
			// Headset and controllers too: Standable reads devices through its hook on this call
			// (getDriverPoseFromID), e.g. "Calibrate Floor/Bed at Controller" needs a controller there.
			for (auto &ik : g_index_key) {
				InPose ip;
				{
					std::lock_guard<std::mutex> lock(g_in_mutex);
					ip = g_in[ik.second];
				}
				if (!ip.valid) continue;
				DriverPose_t dp{};
				dp.qWorldFromDriverRotation.w = dp.qDriverFromHeadRotation.w = 1;
				dp.vecPosition[0] = ip.p[0]; dp.vecPosition[1] = ip.p[1]; dp.vecPosition[2] = ip.p[2];
				dp.qRotation.w = ip.q[3]; dp.qRotation.x = ip.q[0]; dp.qRotation.y = ip.q[1]; dp.qRotation.z = ip.q[2];
				bool ok = tracking(ik.second, ip);
				for (int i = 0; i < 3; i++) { dp.vecVelocity[i] = ip.v[i]; dp.vecAngularVelocity[i] = ip.w[i]; }
				dp.deviceIsConnected = true;
				dp.poseIsValid = ok;
				dp.result = ok ? TrackingResult_Running_OK : TrackingResult_Running_OutOfRange;
				hostp->TrackedDevicePoseUpdated(ik.first, dp, sizeof dp);
			}
		}
		provider->RunFrame();
		frames++;
		if (g_pose_stdin && frames % 180 == 0) {
			// every ~2 s: headset height, lost inputs, Standable outputs (valid, height, age)
			char buf[1024];
			int n = 0;
			{
				std::lock_guard<std::mutex> lock(g_in_mutex);
				n += snprintf(buf + n, sizeof buf - n, "summary: hmd y=%.2f v=(%.2f %.2f %.2f) right v=(%.2f %.2f %.2f) lost=[", g_in[0].p[1],
				              g_in[0].v[0], g_in[0].v[1], g_in[0].v[2], g_in[2].v[0], g_in[2].v[1], g_in[2].v[2]);
				for (int k = 10; k < 18; k++)
					if (!tracking(k, g_in[k])) n += snprintf(buf + n, sizeof buf - n, "%d ", k);
			}
			n += snprintf(buf + n, sizeof buf - n, "] out:");
			int64_t now = std::chrono::steady_clock::now().time_since_epoch().count();
			std::lock_guard<std::mutex> lock(g_outsum_mutex);
			for (int k = 20; k < 28; k++) {
				auto &o = g_outsum[k];
				if (!o.t_ns) n += snprintf(buf + n, sizeof buf - n, " %d:none", k);
				else n += snprintf(buf + n, sizeof buf - n, " %d:%s%.2f/%.1fs", k, o.valid ? "" : "INVALID", o.y, (now - o.t_ns) / 1e9);
			}
			logf("%s", buf);
		}
		if (g_pose_stdin && g_idle_exit > 0) {
			int64_t last = g_last_input_ns.load();
			double idle = (std::chrono::steady_clock::now().time_since_epoch().count() - last) / 1e9;
			if (last && idle > g_idle_exit) {
				logf("no input poses for %.0f s (VR session over?): exiting", idle);
				break;
			}
		}
		next += std::chrono::microseconds(11111);
		std::this_thread::sleep_until(next);
	}
	logf("ran %llu frames; devices:", (unsigned long long)frames);
	{
		std::lock_guard<std::mutex> lock(g_dev_mutex);
		for (size_t i = 0; i < g_devices.size(); i++) {
			const Device &d = g_devices[i];
			logf("  %zu \"%s\" class=%d poses=%llu last=(%.3f %.3f %.3f) valid=%d", i, d.serial.c_str(), d.cls,
			     (unsigned long long)d.pose_count, d.pose.vecPosition[0], d.pose.vecPosition[1], d.pose.vecPosition[2],
			     d.pose.poseIsValid);
		}
	}
	{
		std::lock_guard<std::mutex> lock(g_in_mutex);
		for (int k = 0; k < 32; k++)
			if (g_in[k].count) logf("  input key %d: %llu records", k, (unsigned long long)g_in[k].count);
	}
	if (g_csv) fclose(g_csv);
	g_exiting = true;
	provider->Cleanup();
	logf("Cleanup done");
	return 0;
}
