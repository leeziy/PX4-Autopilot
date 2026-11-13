/* SPDX-License-Identifier: BSD-3-Clause */
#include <px4_platform_common/px4_work_queue/WorkItem.hpp>
#include <px4_platform_common/log.h>
#include <px4_platform_common/time.h>

#include <pthread.h>

namespace
{
pthread_mutex_t registry_mutex;
pthread_once_t registry_once = PTHREAD_ONCE_INIT;

void init_mutex()
{
	pthread_mutexattr_t attr;
	pthread_mutexattr_init(&attr);
	pthread_mutexattr_settype(&attr, PTHREAD_MUTEX_RECURSIVE);
	pthread_mutex_init(&registry_mutex, &attr);
	pthread_mutexattr_destroy(&attr);
}

struct alignas(64) Entry {
	// Identity is protected by the registry mutex and unchanged while running.
	px4::WorkItem *item{nullptr};
	uint32_t target{0};
	uint16_t instance{0};
	std::atomic<px4::TriggerMode> mode{px4::TriggerMode::Native};
	std::atomic<bool> ready{false};
	std::atomic<bool> running{false};
	std::atomic<bool> closing{false};
	// Pin the queue during an automatic callback; shutdown waits before detaching.
	std::atomic<unsigned> releases{0};
};

static_assert(__atomic_always_lock_free(sizeof(int), nullptr), "trigger state must be lock-free");
static_assert(__atomic_always_lock_free(sizeof(bool), nullptr), "trigger state must be lock-free");
static_assert(__atomic_always_lock_free(sizeof(px4::TriggerMode), nullptr), "trigger mode must be lock-free");
static_assert(__atomic_always_lock_free(sizeof(unsigned), nullptr), "trigger references must be lock-free");

Entry entries[64];
thread_local int running_slot{-1};

void wait_for_releases(Entry &entry)
{
	while (entry.releases.load() != 0) { px4_usleep(1000); }
}
}

namespace px4
{

TriggerRegistryLock::TriggerRegistryLock()
{
	pthread_once(&registry_once, init_mutex);
	pthread_mutex_lock(&registry_mutex);
}

TriggerRegistryLock::~TriggerRegistryLock()
{
	pthread_mutex_unlock(&registry_mutex);
}

WorkItem::~WorkItem()
{
	UnregisterManualTrigger();
	TriggerRegistryLock lock;
	Deinit();
	const int slot = _trigger_slot.load();

	if (slot >= 0) {
		// Keep the independent entry alive until EndTriggerRun() has finished.
		entries[slot].item = nullptr;
	}
}

bool WorkItem::ChangeWorkQueue(const wq_config_t &config)
{
	TriggerRegistryLock lock;
	const int slot = _trigger_slot.load();

	if (slot < 0) { return Init(config); }

	auto &entry = entries[slot];

	if (entry.closing.exchange(true)) { return false; }

	// Close admission, drain queued releases, then check the run flag under the
	// ordering established by Remove() and BeginTriggerRun()'s queue lock.
	if (_wq) { _wq->Remove(this); }

	wait_for_releases(entry);

	if (entry.running.load()) {
		entry.closing.store(false);
		return false;
	}

	const bool result = Init(config);
	entry.closing.store(false);
	return result;
}

void WorkItem::RegisterManualTrigger(TriggerTarget target, uint16_t instance)
{
	TriggerRegistryLock lock;

	if (_trigger_slot.load() >= 0) { return; }

	for (const auto &entry : entries) {
		if (entry.item && entry.target == static_cast<uint32_t>(target) && entry.instance == instance) {
			PX4_ERR("duplicate trigger target %s:%u", ItemName(), unsigned(instance));
			return;
		}
	}

	for (unsigned i = 0; i < sizeof(entries) / sizeof(entries[0]); ++i) {
		auto &entry = entries[i];

		if (!entry.item && !entry.running.load()) {
			entry.item = this;
			entry.target = static_cast<uint32_t>(target);
			entry.instance = instance;
			entry.mode.store(TriggerMode::Native);
			entry.ready.store(false);
			entry.closing.store(false);
			entry.releases.store(0);
			_trigger_slot.store(i);
			return;
		}
	}

	PX4_ERR("trigger registry full: %s", ItemName());
}

bool WorkItem::AutomaticSchedulingAllowed() const
{
	return TriggerSchedulingAllowed(false, false);
}

bool WorkItem::TriggerSchedulingAllowed(bool manual, bool stopping) const
{
	const int slot = _trigger_slot.load();

	if (slot < 0 || stopping) { return true; }

	const auto &entry = entries[slot];
	return !entry.closing.load() && entry.mode.load() == (manual ? TriggerMode::Manual : TriggerMode::Native);
}

void WorkItem::ScheduleNow()
{
	const int slot = _trigger_slot.load();

	if (slot < 0) {
		if (_wq) { _wq->Add(this); }

		return;
	}

	auto &entry = entries[slot];
	entry.releases.fetch_add(1);

	if (AutomaticSchedulingAllowed() && _wq) { _wq->Add(this); }

	entry.releases.fetch_sub(1);
}

void WorkItem::ScheduleForStop()
{
	// Shutdown is a lifecycle operation, serialized with queue migration and UDP
	// commands. Normal message releases never enter this path.
	TriggerRegistryLock lock;
	const int slot = _trigger_slot.load();

	if (slot >= 0) {
		entries[slot].closing.store(true);
		entries[slot].ready.store(false);
	}

	if (_wq) { _wq->Add(this, false, true); }
}

TriggerResult WorkItem::TriggerCommand(uint32_t target, uint16_t instance, bool set_mode, TriggerMode mode)
{
	// Only command processing and lifecycle management use this mutex. Native
	// callbacks and workers never acquire it, including unregistered WorkItems.
	TriggerRegistryLock lock;

	for (auto &entry : entries) {
		if (!entry.item || entry.target != target || entry.instance != instance) { continue; }

		if (entry.closing.load()) { return TriggerResult::Stopping; }

		if (!entry.ready.load() || !entry.item->_wq) { return TriggerResult::NotReady; }

		if (!set_mode) {
			if (entry.mode.load() != TriggerMode::Manual) { return TriggerResult::WrongMode; }

			entry.item->_wq->Add(entry.item, true);
			return TriggerResult::Accepted;
		}

		if (mode != TriggerMode::Native && mode != TriggerMode::Manual) { return TriggerResult::BadCommand; }

		if (entry.mode.load() == mode) { return TriggerResult::Ok; }

		// Running work is allowed to finish. The queue admission check and Remove
		// share the existing queue lock; no stale native insertion can follow it.
		entry.mode.store(mode);
		entry.item->CancelAutomaticSchedule();
		entry.item->_wq->Remove(entry.item);

		if (mode == TriggerMode::Native) {
			entry.item->ResumeAutomaticSchedule();
			entry.item->ScheduleNow();
		}

		return TriggerResult::Ok;
	}

	return TriggerResult::UnknownTarget;
}

TriggerRunTicket WorkItem::BeginTriggerRun()
{
	// Called with this item's queue lock held, before a concurrent Remove().
	TriggerRunTicket ticket;
	const int slot = _trigger_slot.load();

	if (slot >= 0) {
		auto &entry = entries[slot];
		entry.running.store(true);
		running_slot = slot;
		ticket.slot = slot;
	}

	return ticket;
}

void WorkItem::EndTriggerRun(const TriggerRunTicket &ticket)
{
	if (ticket.slot < 0) { return; }

	auto &entry = entries[ticket.slot];
	running_slot = -1;
	entry.ready.store(!entry.closing.load());
	// Last access: the registry may reuse this entry after this store, even if
	// Run() deleted its WorkItem. No object pointer or registry mutex is needed.
	entry.running.store(false);
}

void WorkItem::UnregisterManualTrigger()
{
	const int slot = _trigger_slot.load();

	if (slot < 0) { return; }

	auto &entry = entries[slot];
	{
		TriggerRegistryLock lock;
		entry.closing.store(true);
		entry.ready.store(false);

		if (_wq) { _wq->Remove(this); }
	}

	// Never hold registry or timer locks while waiting for a worker/callback.
	wait_for_releases(entry);

	while (running_slot != slot && entry.running.load()) { px4_usleep(1000); }

	CancelAutomaticSchedule();
	WaitForAutomaticSchedule();
}

} // namespace px4
