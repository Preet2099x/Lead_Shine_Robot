#pragma once
// Drive bring-up: reset, PDO / watchdog configuration, baud scan, reconnect.
void initDrives();       // NMT reset every drive, wait for boot-up, then configure each
bool scanBus();          // try every supported baud rate, adopt the first one a drive answers on
void maintainDrives();   // reconfigure drives that rebooted, retry missing drives
