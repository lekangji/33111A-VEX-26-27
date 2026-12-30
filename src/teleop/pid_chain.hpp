#pragma once

namespace pid_test::chain {

enum class Status { RUNNING, COMPLETE, CANCELED };
inline constexpr unsigned legCount = 6;

bool exporting();
void start(unsigned run);
Status update(const char* cancelReason);
unsigned legNumber();

} // namespace pid_test::chain
