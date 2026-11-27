// SPDX-License-Identifier: LicenseRef-AGPL-3.0-only-OpenSSL

#ifndef CHIAKI_DUALSENSEBTHAPTICS_H
#define CHIAKI_DUALSENSEBTHAPTICS_H

#include <chiaki/dualsensebt.h>
#include <chiaki/log.h>

#include <QByteArray>
#include <QObject>
#include <QString>

#include <SDL.h>

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <deque>
#include <mutex>
#include <thread>

#if !SDL_VERSION_ATLEAST(2, 0, 18)
// SDL_hid_* is only available since SDL 2.0.18; Open() fails and rumble is used instead
typedef struct SDL_hid_device_ SDL_hid_device;
#endif

// Over Bluetooth the DualSense does not expose an audio device, so the console's
// 3 kHz haptics stream is written directly as HID output report 0x32.
//
// The console's haptics arrive in network-paced bursts, but the controller plays
// them at a fixed rate. PushSamples() only queues samples; a dedicated sender
// thread drains the queue on a steady clock (one report per 64 or 32 frames),
// keeping a small jitter buffer and bounding latency by dropping the oldest data.
//
// Tuning through environment variables (read once in Open()):
//   CHIAKI_BT_HAPTICS_SINGLE=1      one 32-frame block per report every 10.67 ms
//                                   (default: two blocks per report every 21.33 ms)
//   CHIAKI_BT_HAPTICS_CTRL_BUFFER=n controller-side audio buffer length, 16..128 (default 48)
//   CHIAKI_BT_HAPTICS_PREFILL_MS=n  host jitter buffer before playback starts (default 22)
//   CHIAKI_BT_HAPTICS_MAX_MS=n      host queue cap before the oldest data is dropped (default 96)
//   CHIAKI_BT_HAPTICS_GRACE_MS=n    wait up to n ms for a full report instead of padding a
//                                   partial one with silence, 0..10 (default 3, 0 = off)
// Windows only:
//   CHIAKI_BT_HAPTICS_UNPADDED=0    always write through SDL, which pads every report to the
//                                   device's longest output report (default: try the real size)
//   CHIAKI_BT_HAPTICS_PRECISE=0     pace with the default timed wait instead of a
//                                   high-resolution waitable timer
//   CHIAKI_BT_HAPTICS_PRIORITY=0    keep the sender thread at normal priority
class DualSenseBtHaptics : public QObject
{
	Q_OBJECT

	public:
		explicit DualSenseBtHaptics(ChiakiLog *log, QObject *parent = nullptr);
		~DualSenseBtHaptics() override;

		bool Open(const QString &hid_path);
		void Close();
		bool IsOpen() const { return dev != nullptr && !failed.load(); }
		QString GetPath() const { return path; }

		// Interleaved stereo (L, R) signed 8-bit samples at 3 kHz
		void PushSamples(const QByteArray &samples);

	private:
		void SenderLoop();
		bool SendReport(const uint8_t *samples, size_t size);
		bool WriteReport(const uint8_t *data, size_t size, QString *error);
		void WaitUntil(std::unique_lock<std::mutex> &lk, std::chrono::steady_clock::time_point t);
		void WaitForFullReport(std::unique_lock<std::mutex> &lk, std::chrono::steady_clock::time_point deadline);
#ifdef _WIN32
		void WinOpen(const QString &hid_path);
		void WinClose();
		void WinCloseHandle();
#endif

		ChiakiLog *log;
		SDL_hid_device *dev = nullptr;
		QString path;

		// configuration
		bool double_block = true;
		uint8_t ctrl_buffer = 48;
		size_t report_bytes = 128;      // sample bytes per report
		size_t prefill_bytes = 132;
		size_t max_bytes = 576;
		std::chrono::milliseconds grace{3};

#ifdef _WIN32
		// HANDLEs, kept as void * so this header does not pull in windows.h
		void *win_handle = nullptr;      // overlapped handle for unpadded writes
		void *win_write_event = nullptr;
		void *win_timer = nullptr;       // high-resolution waitable timer
		bool win_unpadded_confirmed = false;
		bool win_raise_priority = true;
#endif

		// report state (sender thread only)
		uint8_t report[CHIAKI_DUALSENSE_BT_HAPTICS_REPORT_SIZE];
		uint8_t seq = 0;
		uint8_t packet_counter = 0;
		int consecutive_failures = 0;

		// queue shared between PushSamples() and the sender thread
		std::mutex mutex;
		std::condition_variable cond;
		std::deque<uint8_t> queue;
		bool stop = false;
		std::thread sender;
		std::atomic<bool> failed{false};

		// statistics, logged on close
		uint64_t stat_reports = 0;
		uint64_t stat_underruns = 0;
		uint64_t stat_dropped_bytes = 0;
		uint64_t stat_partial = 0;       // reports sent with fewer samples than they hold
		uint64_t stat_late = 0;          // reports sent more than 4 ms after their slot
		double stat_late_max_ms = 0;
		double stat_write_ms_total = 0;
		double stat_write_ms_max = 0;
};

#endif // CHIAKI_DUALSENSEBTHAPTICS_H
