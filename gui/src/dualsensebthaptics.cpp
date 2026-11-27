// SPDX-License-Identifier: LicenseRef-AGPL-3.0-only-OpenSSL

#ifdef _WIN32
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#ifndef CREATE_WAITABLE_TIMER_HIGH_RESOLUTION
#define CREATE_WAITABLE_TIMER_HIGH_RESOLUTION 0x00000002
#endif
#include <string>
#endif

#include <dualsensebthaptics.h>

#include <QtGlobal>

#include <algorithm>
#include <chrono>
#include <cstring>
#include <vector>

// The report layout and CRC live in lib/src/dualsensebt.c
#define DS_BT_HAPTICS_BLOCK_SIZE CHIAKI_DUALSENSE_BT_HAPTICS_BLOCK_SIZE
#define DS_BT_HAPTICS_SAMPLE_RATE CHIAKI_DUALSENSE_BT_HAPTICS_RATE
#define DS_BT_HAPTICS_FRAME_BYTES 2 // L + R, one byte each
#define DS_BT_HAPTICS_MAX_FAILURES 50
#define DS_BT_HAPTICS_LATE_MS 4.0

static int EnvInt(const char *name, int def, int min, int max)
{
	bool ok = false;
	int v = qEnvironmentVariableIntValue(name, &ok);
	if(!ok)
		return def;
	return std::clamp(v, min, max);
}

#ifdef _WIN32
static bool EnvFlag(const char *name, bool def)
{
	bool ok = false;
	int v = qEnvironmentVariableIntValue(name, &ok);
	return ok ? v != 0 : def;
}
#endif

static double ToMs(std::chrono::steady_clock::duration d)
{
	return std::chrono::duration<double, std::milli>(d).count();
}

static size_t MsToBytes(int ms)
{
	size_t frames = ((size_t)ms * DS_BT_HAPTICS_SAMPLE_RATE + 999) / 1000;
	return frames * DS_BT_HAPTICS_FRAME_BYTES;
}

DualSenseBtHaptics::DualSenseBtHaptics(ChiakiLog *log, QObject *parent)
	: QObject(parent), log(log)
{
	static_assert(sizeof(report) == CHIAKI_DUALSENSE_BT_HAPTICS_REPORT_SIZE, "unexpected haptics report size");
	memset(report, 0, sizeof(report));
}

DualSenseBtHaptics::~DualSenseBtHaptics()
{
	Close();
}

bool DualSenseBtHaptics::Open(const QString &hid_path)
{
	Close();
	if(hid_path.isEmpty())
		return false;
#if SDL_VERSION_ATLEAST(2, 0, 18)
	double_block = qEnvironmentVariableIntValue("CHIAKI_BT_HAPTICS_SINGLE") == 0;
	ctrl_buffer = (uint8_t)EnvInt("CHIAKI_BT_HAPTICS_CTRL_BUFFER", 48, 16, 128);
	report_bytes = double_block ? 2 * DS_BT_HAPTICS_BLOCK_SIZE : DS_BT_HAPTICS_BLOCK_SIZE;
	// Just over one double-block report (21.33 ms), so an effect starts with a full first report
	int prefill_ms = EnvInt("CHIAKI_BT_HAPTICS_PREFILL_MS", 22, 0, 500);
	int max_ms = EnvInt("CHIAKI_BT_HAPTICS_MAX_MS", 96, 0, 1000);
	grace = std::chrono::milliseconds(EnvInt("CHIAKI_BT_HAPTICS_GRACE_MS", 3, 0, 10));
	prefill_bytes = MsToBytes(prefill_ms);
	max_bytes = std::max(MsToBytes(max_ms), prefill_bytes + report_bytes);

	if(SDL_hid_init() != 0)
	{
		CHIAKI_LOGE(log, "DualSense BT haptics: SDL_hid_init failed: %s", SDL_GetError());
		return false;
	}
	dev = SDL_hid_open_path(hid_path.toUtf8().constData(), 0);
	if(!dev)
	{
		CHIAKI_LOGE(log, "DualSense BT haptics: could not open HID device %s: %s", hid_path.toUtf8().constData(), SDL_GetError());
		SDL_hid_exit();
		return false;
	}
	path = hid_path;
	seq = 0;
	packet_counter = 0;
	consecutive_failures = 0;
	stat_reports = stat_underruns = stat_dropped_bytes = 0;
	stat_partial = stat_late = 0;
	stat_late_max_ms = stat_write_ms_total = stat_write_ms_max = 0;
	failed = false;
#ifdef _WIN32
	WinOpen(hid_path);
#endif
	{
		std::lock_guard<std::mutex> lk(mutex);
		queue.clear();
		stop = false;
	}
	sender = std::thread([this] { SenderLoop(); });
	CHIAKI_LOGI(log, "DualSense BT haptics: streaming haptics to %s via output report 0x32 "
		"(%s blocks, controller buffer %u, prefill %d ms, max %d ms, grace %d ms)",
		hid_path.toUtf8().constData(), double_block ? "double" : "single",
		(unsigned)ctrl_buffer, prefill_ms, max_ms, (int)grace.count());
	return true;
#else
	CHIAKI_LOGW(log, "DualSense BT haptics: requires SDL 2.0.18 or newer, using rumble haptics instead");
	return false;
#endif
}

void DualSenseBtHaptics::Close()
{
	if(sender.joinable())
	{
		{
			std::lock_guard<std::mutex> lk(mutex);
			stop = true;
		}
		cond.notify_all();
		sender.join();
	}
#ifdef _WIN32
	WinClose();
#endif
	if(!dev)
		return;
#if SDL_VERSION_ATLEAST(2, 0, 18)
	SDL_hid_close(dev);
	SDL_hid_exit();
#endif
	dev = nullptr;
	CHIAKI_LOGI(log, "DualSense BT haptics: closed %s (reports sent %llu, playback gaps %llu, dropped %llu ms of backlog)",
		path.toUtf8().constData(), (unsigned long long)stat_reports, (unsigned long long)stat_underruns,
		(unsigned long long)(stat_dropped_bytes / DS_BT_HAPTICS_FRAME_BYTES * 1000 / DS_BT_HAPTICS_SAMPLE_RATE));
	CHIAKI_LOGI(log, "DualSense BT haptics: timing: write %.2f ms avg / %.2f ms max, "
		"late reports %llu (max %.2f ms late), partial reports %llu",
		stat_reports ? stat_write_ms_total / (double)stat_reports : 0.0, stat_write_ms_max,
		(unsigned long long)stat_late, stat_late_max_ms, (unsigned long long)stat_partial);
	path.clear();
}

void DualSenseBtHaptics::PushSamples(const QByteArray &samples)
{
	if(!IsOpen() || samples.isEmpty())
		return;
	{
		std::lock_guard<std::mutex> lk(mutex);
		queue.insert(queue.end(), samples.constBegin(), samples.constEnd());
	}
	cond.notify_one();
}

void DualSenseBtHaptics::SenderLoop()
{
	using clock = std::chrono::steady_clock;
	const size_t frames_per_report = report_bytes / DS_BT_HAPTICS_FRAME_BYTES;
	const auto period = std::chrono::nanoseconds((int64_t)frames_per_report * 1000000000LL / DS_BT_HAPTICS_SAMPLE_RATE);
	const auto prefill_wait = period * ((prefill_bytes + report_bytes - 1) / report_bytes + 1);

	std::vector<uint8_t> block(report_bytes);
	bool playing = false;
	clock::time_point next = clock::now();

#ifdef _WIN32
	// This thread is an audio renderer: a missed slot is felt as a gap
	if(win_raise_priority && !SetThreadPriority(GetCurrentThread(), THREAD_PRIORITY_HIGHEST))
		CHIAKI_LOGW(log, "DualSense BT haptics: could not raise sender thread priority (error %lu)", GetLastError());
#endif

	std::unique_lock<std::mutex> lk(mutex);
	while(!stop)
	{
		if(!playing)
		{
			// Wait for data, then let a small jitter buffer build up before playback starts.
			cond.wait(lk, [&] { return stop || !queue.empty(); });
			if(stop)
				break;
			if(queue.size() < prefill_bytes)
			{
				cond.wait_until(lk, clock::now() + prefill_wait, [&] { return stop || queue.size() >= prefill_bytes; });
				if(stop)
					break;
			}
			playing = true;
			next = clock::now();
		}

		// Keep latency bounded: if the backlog grew too large, drop the oldest samples.
		if(queue.size() > max_bytes)
		{
			size_t drop = queue.size() - prefill_bytes;
			drop -= drop % DS_BT_HAPTICS_FRAME_BYTES;
			queue.erase(queue.begin(), queue.begin() + (std::ptrdiff_t)drop);
			stat_dropped_bytes += drop;
		}

		if(queue.empty())
		{
			// Ran dry: stop sending and rebuild the jitter buffer when data returns.
			playing = false;
			stat_underruns++;
			continue;
		}

		// A partial report is padded with silence, which puts a hole in the middle of an
		// effect. If the rest is only a few ms away on the network, wait for it instead.
		if(queue.size() < report_bytes && grace.count() > 0)
		{
			WaitForFullReport(lk, clock::now() + grace);
			if(stop)
				break;
		}
		if(queue.size() < report_bytes)
			stat_partial++;

		// How far behind its slot does this report go out?
		double late_ms = ToMs(clock::now() - next);
		if(late_ms > DS_BT_HAPTICS_LATE_MS)
		{
			stat_late++;
			stat_late_max_ms = std::max(stat_late_max_ms, late_ms);
		}

		size_t n = std::min(report_bytes, queue.size());
		std::copy(queue.begin(), queue.begin() + (std::ptrdiff_t)n, block.begin());
		std::fill(block.begin() + (std::ptrdiff_t)n, block.end(), 0);
		queue.erase(queue.begin(), queue.begin() + (std::ptrdiff_t)n);

		lk.unlock();
		bool ok = SendReport(block.data(), block.size());
		lk.lock();
		if(!ok && failed)
			break;

		next += period;
		auto now = clock::now();
		if(now > next + period * 4)
			next = now; // fell far behind (e.g. a stalled write): resync instead of bursting
		WaitUntil(lk, next);
	}
}

void DualSenseBtHaptics::WaitUntil(std::unique_lock<std::mutex> &lk, std::chrono::steady_clock::time_point t)
{
	using clock = std::chrono::steady_clock;
#ifdef _WIN32
	// A timed wait on Windows ends on a scheduler tick (1 ms at best, 15.6 ms by default).
	// A high-resolution waitable timer wakes close to the slot without touching the
	// process timer resolution; the last few hundred microseconds are spun.
	if(win_timer && !stop)
	{
		lk.unlock();
		auto coarse = t - std::chrono::microseconds(300);
		auto now = clock::now();
		if(coarse > now)
		{
			LARGE_INTEGER due;
			// negative = relative, in 100 ns units
			due.QuadPart = -(LONGLONG)(std::chrono::duration_cast<std::chrono::nanoseconds>(coarse - now).count() / 100);
			if(due.QuadPart < 0 && SetWaitableTimer((HANDLE)win_timer, &due, 0, nullptr, nullptr, FALSE))
				WaitForSingleObject((HANDLE)win_timer, INFINITE);
		}
		while(clock::now() < t)
			std::this_thread::yield();
		lk.lock();
		return;
	}
#endif
	cond.wait_until(lk, t, [&] { return stop; });
}

void DualSenseBtHaptics::WaitForFullReport(std::unique_lock<std::mutex> &lk, std::chrono::steady_clock::time_point deadline)
{
	using clock = std::chrono::steady_clock;
#ifdef _WIN32
	// A timed condition wait ends on a scheduler tick. Windows 11 can drop the process
	// back to 15.6 ms ticks when its window is minimized or covered, which would turn
	// a 3 ms grace into a late report. Poll in 0.5 ms steps on the high-resolution timer.
	if(win_timer)
	{
		while(!stop && queue.size() < report_bytes && clock::now() < deadline)
		{
			lk.unlock();
			LARGE_INTEGER due;
			due.QuadPart = -5000; // 0.5 ms, relative, in 100 ns units
			if(SetWaitableTimer((HANDLE)win_timer, &due, 0, nullptr, nullptr, FALSE))
				WaitForSingleObject((HANDLE)win_timer, INFINITE);
			else
				std::this_thread::yield();
			lk.lock();
		}
		return;
	}
#endif
	cond.wait_until(lk, deadline, [&] { return stop || queue.size() >= report_bytes; });
}

bool DualSenseBtHaptics::SendReport(const uint8_t *samples, size_t size)
{
	chiaki_dualsense_bt_haptics_report(report, seq, packet_counter, ctrl_buffer, samples, size, double_block);
	seq = (seq + 1) & 0x0F;
	packet_counter += double_block ? 2 : 1;

	QString error;
	auto write_start = std::chrono::steady_clock::now();
	bool written = WriteReport(report, sizeof(report), &error);
	double write_ms = ToMs(std::chrono::steady_clock::now() - write_start);
	stat_write_ms_max = std::max(stat_write_ms_max, write_ms);
	if(!written)
	{
		if(consecutive_failures++ == 0)
			CHIAKI_LOGW(log, "DualSense BT haptics: HID write failed: %s", error.toUtf8().constData());
		if(consecutive_failures >= DS_BT_HAPTICS_MAX_FAILURES)
		{
			CHIAKI_LOGE(log, "DualSense BT haptics: %d consecutive write failures, giving up", consecutive_failures);
			failed = true;
		}
		return false;
	}
	consecutive_failures = 0;
	stat_reports++;
	stat_write_ms_total += write_ms;
	return true;
}

bool DualSenseBtHaptics::WriteReport(const uint8_t *data, size_t size, QString *error)
{
#ifdef _WIN32
	// SDL's Windows HID backend pads every write to the device's longest output report,
	// which for a Bluetooth DualSense is far longer than this 142-byte report, and all of
	// it goes over the air every 21 ms. Write the real size when the stack accepts it.
	if(win_handle)
	{
		OVERLAPPED ol = {};
		ol.hEvent = (HANDLE)win_write_event;
		ResetEvent(ol.hEvent);
		DWORD done = 0;
		BOOL ok = WriteFile((HANDLE)win_handle, data, (DWORD)size, nullptr, &ol);
		DWORD err = ok ? ERROR_SUCCESS : GetLastError();
		if(!ok && err == ERROR_IO_PENDING)
		{
			if(WaitForSingleObject(ol.hEvent, 250) == WAIT_OBJECT_0)
			{
				ok = GetOverlappedResult((HANDLE)win_handle, &ol, &done, FALSE);
				err = ok ? ERROR_SUCCESS : GetLastError();
			}
			else
			{
				CancelIo((HANDLE)win_handle);
				GetOverlappedResult((HANDLE)win_handle, &ol, &done, TRUE);
				err = WAIT_TIMEOUT;
			}
		}
		if(ok)
		{
			if(!win_unpadded_confirmed)
			{
				win_unpadded_confirmed = true;
				CHIAKI_LOGI(log, "DualSense BT haptics: writing %u-byte reports without padding", (unsigned)size);
			}
			return true;
		}
		if(win_unpadded_confirmed)
		{
			if(error)
				*error = QString("WriteFile error %1").arg((qulonglong)err);
			return false;
		}
		// The very first unpadded write failed: this Bluetooth stack wants full-size
		// reports. Use SDL from now on, starting with this report.
		CHIAKI_LOGI(log, "DualSense BT haptics: unpadded write rejected (error %lu), using padded writes", err);
		WinCloseHandle();
	}
#endif
#if SDL_VERSION_ATLEAST(2, 0, 18)
	if(SDL_hid_write(dev, data, size) >= 0)
		return true;
	if(error)
		*error = QString::fromUtf8(SDL_GetError());
#else
	if(error)
		*error = QStringLiteral("SDL is too old");
#endif
	return false;
}

#ifdef _WIN32
void DualSenseBtHaptics::WinOpen(const QString &hid_path)
{
	win_raise_priority = EnvFlag("CHIAKI_BT_HAPTICS_PRIORITY", true);
	win_unpadded_confirmed = false;
	if(EnvFlag("CHIAKI_BT_HAPTICS_PRECISE", true))
	{
		win_timer = CreateWaitableTimerExW(nullptr, nullptr, CREATE_WAITABLE_TIMER_HIGH_RESOLUTION, TIMER_ALL_ACCESS);
		if(!win_timer)
			CHIAKI_LOGW(log, "DualSense BT haptics: no high-resolution timer (error %lu), using default waits", GetLastError());
	}
	if(EnvFlag("CHIAKI_BT_HAPTICS_UNPADDED", true))
	{
		std::wstring wpath = hid_path.toStdWString();
		HANDLE h = CreateFileW(wpath.c_str(), GENERIC_READ | GENERIC_WRITE, FILE_SHARE_READ | FILE_SHARE_WRITE,
			nullptr, OPEN_EXISTING, FILE_FLAG_OVERLAPPED, nullptr);
		DWORD open_err = h == INVALID_HANDLE_VALUE ? GetLastError() : ERROR_SUCCESS;
		HANDLE ev = h != INVALID_HANDLE_VALUE ? CreateEventW(nullptr, TRUE, FALSE, nullptr) : nullptr;
		if(h != INVALID_HANDLE_VALUE && ev)
		{
			win_handle = h;
			win_write_event = ev;
		}
		else
		{
			if(open_err == ERROR_SUCCESS)
				open_err = GetLastError();
			if(h != INVALID_HANDLE_VALUE)
				CloseHandle(h);
			CHIAKI_LOGW(log, "DualSense BT haptics: could not open %s for unpadded writes (error %lu), using padded writes",
				hid_path.toUtf8().constData(), open_err);
		}
	}
	CHIAKI_LOGI(log, "DualSense BT haptics: Windows pacing %s, sender priority %s, unpadded writes %s",
		win_timer ? "high-resolution timer" : "default", win_raise_priority ? "highest" : "normal",
		win_handle ? "on trial" : "off");
}

void DualSenseBtHaptics::WinCloseHandle()
{
	if(win_handle)
		CloseHandle((HANDLE)win_handle);
	if(win_write_event)
		CloseHandle((HANDLE)win_write_event);
	win_handle = nullptr;
	win_write_event = nullptr;
}

void DualSenseBtHaptics::WinClose()
{
	WinCloseHandle();
	if(win_timer)
		CloseHandle((HANDLE)win_timer);
	win_timer = nullptr;
}
#endif
