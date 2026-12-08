# Linux 6.12 Kernel for Samsung Galaxy A9 (2018) (`SM-A920F` / `a9y18qlte`)

Mainline-based Android 16 GKI (`android16-6.12` @ `b0f6a35f919c`, Linux `6.12.96`) kernel port for Qualcomm SDM660 (`sdm660` / Samsung Galaxy A9 2018).

## Key Bringup Components
- **SoC & Device Tree:** `arch/arm64/boot/dts/qcom/sdm660-samsung-a9y18qlte.dts`, `sdm630.dtsi` GPU/OPP updates, `scripts/make_multi_dtb.py` generating multi-rev DTBs for bootloader `qcom,board-id` revisions `0x01..0x06`.
- **Graphics & Display:**
  - `panel-samsung-ams628rf01.c`: MIPI-DSI command-mode AMOLED driver for Samsung `S6E3FA7 AMS628RF01` with backlight sysfs support (`panel0-backlight`, `0..365` AID brightness curve).
  - `drm/msm` (`Adreno 512` & `MDP5`): non-GPMU register table (`a5xx_non_gpmu_registers`), 4M-cycle `0x3FFFF` interface hang threshold, soft reset / ringbuffer clearing in `adreno_hw_init` / `a5xx_hw_init`, `recover_worker` submit-lock safety, and 60fps MDP5 mixer/vblank fixes.
- **Clocks, Power, PMIC & Peripherals:** `qcom-cpufreq-osm-sdm660.c`, `sm5705_muic.c`, `sm5705_battery.c`, `s2dos03-regulator.c`, `leds-a9-vibrator.c`, `zinitix.c` touchscreen updates, UFS/USB DWC3/QMP/QUSB2 PHY bringup, and `ashmem_c.c`.

## Building
1. Populate built-in firmware from `proprietary_vendor_samsung_a9y18qlte` into `firmware_extra/`:
   ```sh
   mkdir -p firmware_extra
   cp -r ../proprietary_vendor_samsung_a9y18qlte/prebuilt/vendor/firmware/* firmware_extra/
   ```
   *(Or clear `CONFIG_EXTRA_FIRMWARE` if loading all firmware strictly from `/vendor/firmware`.)*
2. Configure and build:
   ```sh
   make ARCH=arm64 CROSS_COMPILE=aarch64-linux-gnu- a9y18qlte_defconfig
   make ARCH=arm64 CROSS_COMPILE=aarch64-linux-gnu- -j$(nproc) Image.gz dtbs
   python3 scripts/make_multi_dtb.py
   ```
