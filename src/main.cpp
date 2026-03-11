#include "main.h"



#if defined(FRAMEWORK_RPI_PICO)

int main()
{
    static Main main_task;
    main_task.setup();
#if defined(FRAMEWORK_USE_FREERTOS)
    vTaskDelete(nullptr); // Deletes the current task (loop task)
#endif
}

#elif defined(FRAMEWORK_ESPIDF)

extern "C" void app_main()
{
    static Main main_task;
    main_task.setup();
#if defined(FRAMEWORK_USE_FREERTOS)
    vTaskDelete(nullptr); // Deletes the current task (loop task)
#endif
}

#elif defined(FRAMEWORK_STM32_CUBE)

int main()
{
    static Main main_task;
    main_task.setup();
#if defined(FRAMEWORK_USE_FREERTOS)
    vTaskDelete(nullptr); // Deletes the current task (loop task)
#endif
}

#elif defined(FRAMEWORK_TEST)

int main(int argc, char **argv)
{
    (void)argc;
    (void)argv;

    static Main main_task;
    main_task.setup();
#if defined(FRAMEWORK_USE_FREERTOS)
    vTaskDelete(nullptr); // Deletes the current task (loop task)
#endif

    return 0;
}

#else // defaults to FRAMEWORK_ARDUINO

namespace { // use anonymous namespace to make items local to this translation unit
    Main* main_task;
} // end namespace

void setup()// cppcheck-suppress unusedFunction
{
    static Main main_taskStatic;
    main_task = &main_taskStatic;
    main_task->setup();
#if defined(FRAMEWORK_USE_FREERTOS)
    //vTaskDelete(nullptr); // Deletes the current task (loop task)
#endif
}


void loop()// cppcheck-suppress unusedFunction
{
#if defined(FRAMEWORK_USE_FREERTOS)
    static uint32_t previous_wake_time_ticks = xTaskGetTickCount();
    xTaskDelayUntil(&previous_wake_time_ticks, 100);
#else
    // delay_ms(100); pico/stdlib.h
#endif
}

#endif