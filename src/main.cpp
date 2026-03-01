#include "main.h"



#if defined(FRAMEWORK_RPI_PICO)

int main()
{
    static Main mainTask;
    mainTask.setup();
#if defined(FRAMEWORK_USE_FREERTOS)
    vTaskDelete(nullptr); // Deletes the current task (loop task)
#endif
}

#elif defined(FRAMEWORK_ESPIDF)

extern "C" void app_main()
{
    static Main mainTask;
    mainTask.setup();
#if defined(FRAMEWORK_USE_FREERTOS)
    vTaskDelete(nullptr); // Deletes the current task (loop task)
#endif
}

#elif defined(FRAMEWORK_STM32_CUBE)

int main()
{
    static Main mainTask;
    mainTask.setup();
#if defined(FRAMEWORK_USE_FREERTOS)
    vTaskDelete(nullptr); // Deletes the current task (loop task)
#endif
}

#elif defined(FRAMEWORK_TEST)

int main(int argc, char **argv)
{
    (void)argc;
    (void)argv;

    static Main mainTask;
    mainTask.setup();
#if defined(FRAMEWORK_USE_FREERTOS)
    vTaskDelete(nullptr); // Deletes the current task (loop task)
#endif

    return 0;
}

#else // defaults to FRAMEWORK_ARDUINO

namespace { // use anonymous namespace to make items local to this translation unit
    Main* mainTask;
} // end namespace

void setup()// cppcheck-suppress unusedFunction
{
    static Main mainTaskStatic;
    mainTask = &mainTaskStatic;
    mainTask->setup();
#if defined(FRAMEWORK_USE_FREERTOS)
    //vTaskDelete(nullptr); // Deletes the current task (loop task)
#endif
}


void loop()// cppcheck-suppress unusedFunction
{
    static uint32_t previous_wake_time_ticks = xTaskGetTickCount();
    xTaskDelayUntil(&previous_wake_time_ticks, 100);
}

#endif