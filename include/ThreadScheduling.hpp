#ifndef THREAD_SCHEDULING_HPP
#define THREAD_SCHEDULING_HPP

namespace radio {

/** @brief Set this worker's scheduling priority, logging a warning if the OS denies it.
 * @param priority Normalized priority in [-1, 1]. Negative values use the policy minimum.
 * @param realtime Select round-robin real-time scheduling when true, ordinary scheduling otherwise.
 */
void set_thread_priority(float priority = 0.5f, bool realtime = true);

} // namespace radio
#endif // THREAD_SCHEDULING_HPP
