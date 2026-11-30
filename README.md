# AcQcomGeniI2c

Qualcomm QUPv3 GENI I2C controller kernel extension for [A64Core](https://github.com/A64Core/A64CorePkg).

> [!WARNING]
> `AcQcomGeniI2c` is in early alpha development and is not yet finalized.

## Build

Requires macOS with Xcode / Command Line Tools and `make`.

```bash
make            # Build build/AcQcomGeniI2c.kext
make fmt-check  # Check code formatting
make clean      # Remove build/
```

## Credits

- [Linux](https://github.com/torvalds/linux) -- Qualcomm GENI serial engine register and I2C sequence reference (`include/linux/soc/qcom/geni-se.h`, `drivers/soc/qcom/qcom-geni-se.c`, `GPL-2.0-only`).

## License

GNU General Public License v2.0 only (`GPL-2.0-only`). See [LICENSE](LICENSE).
