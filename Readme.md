# sc16is750

NXP SC16IS750 I2C/SPI 桥接串口的非官方 Windows ARM64 驱动（KMDF 1.33 + SerCx2），绑定 `ACPI\DIXY0101` 与 `ACPI\SC16IS750`，注册为系统标准 COM 端口。

## 依赖

- 系统：Windows 11 22H2+（Build >= 22621）
- 前置驱动：对应 I2C / SPI 总线控制器驱动（鲲鹏 920 上为 `hisi02a2` / `hisi0173`）；若 ACPI 提供了 `GpioInt` 中断则配合 `hisi0181`，无中断资源时自动回退轮询。

## Quick Start

没有 WHQL 签名，装之前先开测试签名（重启生效）：

```cmd
bcdedit /set testsigning on
```

安装或临时加载：

```cmd
pnputil /add-driver sc16is750.inf /install
:: WinPE 下直接：
drvload sc16is750.inf
```

自己编译（需要 VS 2022/2026 + WDK 10.0.26100/28000）：

```powershell
msbuild sc16is750.sln /p:Configuration=Release /p:Platform=ARM64
```

纯 C 离线单测（`test_sc16is750`）：

```cmd
:: Windows (Developer Command Prompt, nmake + cl)
cd tests && nmake /nologo /f Makefile.nmake test
```

```bash
# Linux / WSL (gcc + qemu-aarch64)
make -C tests test test-arm64
```

## 开源协议

`AGPL-3.0-or-later`，详见 [LICENSE](LICENSE)。
