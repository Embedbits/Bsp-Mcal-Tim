#===================== Integration tests configuration ========================#
# Integration tests of Tim module on target (STM32C0, compile and link only). Registered in module
# CMakeLists.txt by IntegrationTesting_AddPath() and created by
# IntegrationTesting_Generate() in "IntegrationTest" build
# (see EmBi_Platform/CMake/IntegrationTesting/README.md).
#
# No external wiring: the timer output (TIM1_CH1 PA8) is read back by the GPIO input data register.
#
# The test set is independent - target interface (entry point, initialization,
# fault handlers, system reset) is implemented by ItTarget_Tim.c and
# all libraries of the firmware are listed here.

# StartUp calls BspMain() - the entry point of the test firmware is provided by
# the test set (BspMain.h, ItTarget_Tim.c)
if(NOT TARGET BspMain_Lib)
    add_library(BspMain_Lib INTERFACE)
    target_include_directories(BspMain_Lib INTERFACE ${CMAKE_CURRENT_SOURCE_DIR})
endif()

IntegrationTesting_Add_Test(
    NAME            Tim
    TEST_SOURCE     ItTest_Tim.c
    SOURCES         ItTarget_Tim.c      # Target interface of the test set
    LINK_LIBS       StartUp_Lib         # Startup code (calls BspMain)
                    Nvic_Lib            # Fault handlers, system reset (ItTarget)
                    DbgMcu_Lib          # Timer freeze in debug halt (ItTarget)
                    Tim_Lib             # incl. Gpio_Lib - pin level of timer output (TIM1_CH1)
    TIMEOUT         90
)
