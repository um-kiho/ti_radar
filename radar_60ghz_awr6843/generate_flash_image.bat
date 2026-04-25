@echo off
SETLOCAL ENABLEEXTENSIONS
SETLOCAL ENABLEDELAYEDEXPANSION
REM =============================================================
REM Generate mmWave meta image for UniFlash programming
REM Called as CCS Post-build step
REM Usage: generate_flash_image.bat <BUILD_DIR> <PROJ_NAME>
REM =============================================================

SET BUILD_DIR=%1
SET PROJ_NAME=%2

IF "%BUILD_DIR%"=="" (
    echo Error: BUILD_DIR not specified
    exit /b 1
)
IF "%PROJ_NAME%"=="" (
    echo Error: PROJ_NAME not specified
    exit /b 1
)

SET MMWAVE_SDK_INSTALL_PATH=C:/ti/mmwave_sdk_03_06_02_00-LTS/packages
SET MMWAVE_SDK_DEVICE=awr6843

SET INPUT_ELF=%BUILD_DIR%/%PROJ_NAME%.out
SET OUTPUT_FLASH=%BUILD_DIR%/%PROJ_NAME%_flash.bin
SET BSS_IMAGE=%MMWAVE_SDK_INSTALL_PATH%/../firmware/radarss/xwr6xxx_radarss_rprc.bin
SET DSS_ELF=%BUILD_DIR%/../radar_60ghz_awr6843_dss_new/Release/radar_60ghz_awr6843_dss_new.out
SET DSS_ARG=NULL
SET DSS_PATH_FILE=%BUILD_DIR%/../dss_image_path.txt

IF NOT EXIST "%INPUT_ELF%" (
    echo Error: Linker output %INPUT_ELF% not found
    exit /b 1
)

IF NOT EXIST "%BSS_IMAGE%" (
    echo Error: Required BSS image not found: %BSS_IMAGE%
    exit /b 1
)

IF EXIST "%DSS_ELF%" (
    SET DSS_ARG=%DSS_ELF%
)
IF EXIST "%DSS_PATH_FILE%" (
    set /p DSS_PATH_FROM_FILE=<"%DSS_PATH_FILE%"
    IF NOT "!DSS_PATH_FROM_FILE!"=="" IF EXIST "!DSS_PATH_FROM_FILE!" (
        SET DSS_ARG=!DSS_PATH_FROM_FILE!
    )
)

echo.
echo ================================================================
echo  Generating flash image for UniFlash...
echo  Input:  %INPUT_ELF%
echo  BSS:    %BSS_IMAGE%
echo  DSS:    %DSS_ARG%
echo  Output: %OUTPUT_FLASH%
echo ================================================================

call "%MMWAVE_SDK_INSTALL_PATH%/scripts/windows/generateMetaImage.bat" "%OUTPUT_FLASH%" 0x00000006 "%INPUT_ELF%" "%BSS_IMAGE%" "%DSS_ARG%"

IF EXIST "%OUTPUT_FLASH%" (
    echo.
    echo ================================================================
    echo  Flash image ready: %OUTPUT_FLASH%
    echo  Use this file in UniFlash to program the board.
    echo ================================================================
    exit /b 0
) ELSE (
    echo Error: Flash image generation failed!
    exit /b 1
)
