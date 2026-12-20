#======================== Unit tests configuration ============================#
# Unit tests of Cec module. Registered in module CMakeLists.txt by
# UnitTesting_AddPath() and created by UnitTesting_Generate() in "UnitTest"
# build (see EmBi_Platform/CMake/UnitTesting/README.md).

get_filename_component(CEC_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../.." ABSOLUTE)
get_filename_component(MCAL_DIR "${CEC_DIR}/.." ABSOLUTE)

# The two sources of the module are compiled for every line: Cec.c checks the CEC peripheral
# in every function (on STM32H503, which has none, it only returns the error value) and
# Cec_Reg.c holds the register access.
# CEC_ISR flags are rc_w1 (cleared by writing 1) - plain RegMem does not emulate this, most
# tests therefore do not assert the raw ISR value after a clear (only the resulting module
# state / callback), one dedicated test uses the HW model of RegMem to prove the write pattern.
UnitTesting_Add_Test(
    NAME            Cec
    TEST_SOURCE     Test_Cec.c
    UUT_SOURCES     ${CEC_DIR}/Cec.c
                    ${CEC_DIR}/Cec_Reg.c
    MOCK_HEADERS    ${MCAL_DIR}/Rcc/Rcc_Port.h
                    ${MCAL_DIR}/Nvic/Nvic_Port.h
                    ${MCAL_DIR}/Gpio/Gpio_Port.h
                    ${MCAL_DIR}/Exti/Exti_Port.h
    INCLUDE_DIRS    ${CEC_DIR}
                    ${MCAL_DIR}/Rcc
                    ${MCAL_DIR}/Nvic
                    ${MCAL_DIR}/Gpio
                    ${MCAL_DIR}/Exti
    LINK_LIBS       ut_RegMem                           # Registers in host memory
                    ut_CmsisHost                        # CMSIS core intrinsics on host
    FORCE_INCLUDES  ${UNIT_TESTING_CMSIS_HOST_HEADER}   # Replaces cmsis_gcc.h
    HOST_LIBS       Ral_Lib                             # ST LL compiled for host
    COVERAGE_EXCLUDE ".*/Ral/.*"
    RUN_SERIAL
)
