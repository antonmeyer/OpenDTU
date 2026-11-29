// SPDX-License-Identifier: GPL-2.0-or-later
#pragma once

#include <TaskSchedulerDeclarations.h>
#include <cstdint>

#define INVERTER_UPDATE_SETTINGS_INTERVAL 60000l

class InverterSettingsClass {
public:
    InverterSettingsClass();
    void init(Scheduler& scheduler);

private:
    void settingsLoop();
    void hoyLoop();
#ifdef HOY_RADIO_TASK
    static void radioTask(void* arg);
#endif

    Task _settingsTask;
    Task _hoyTask;
};

extern InverterSettingsClass InverterSettings;
