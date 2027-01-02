# Required Upstream UniXNU Core Patches (Pending PRs)

Until merged into [UniXNU/UniXNU](https://github.com/UniXNU/UniXNU), the patches
in this directory are applied to the pinned core checkout before
`scripts/package.sh` assembles the **real-hardware** `payload.img` (ADT),
`boot.img` (Android boot image header v2) and the kernel collection for
TB371FC (and the TB-J716F board it was derived from).

The pins live in `.github/workflows/package.yml` (`UniXNU` core `13774047`,
GopFramebuffer submodule `96c18349`) and `codemagic.yaml`; apply the patches
in filename order:

| Patch | Target | Why the board needs it |
| --- | --- | --- |
| `0001-devicetree-emit-aapl-phandle.patch` | `scripts/unixnu/devicetree.py` | XNU `AddPHandle`/`FindPHandle` indexes ADT nodes by `AAPL,phandle`. Without it, timer/GIC interrupt lookup hits a NULL pointer abort in `IODTGetICellCounts`. |
| `0002-bootimg-support-header-version-2.patch` | `scripts/unixnu/bootimg.py`, `scripts/unixnu/test_bootimg.py` | The SM8250 ABL requires Android boot image header v2 (1660-byte header + page-aligned `--dtb` section at `dtb_offset`). Includes offline unit tests (`test_bootimg.py`). |
| `0003-components-decouple-board-dependencies.patch` | `components.toml`, `scripts/unixnu/*` | Lets the board manifest pick kernel components without pulling the reference board's dependencies. |
| `0004-prepare-xnu-source-blob-cache.patch` | XNU blob build scripts | Caches the prepared XNU source so a kernel rebuild does not re-fetch and re-patch the tree. |
| `0005-firmware-keep-shipped-vfrcompile-generated-files.patch` | `scripts/unixnu/firmware.py` | BaseTools' VfrCompile regenerates `VfrLexer.cpp`/`VfrSyntax.cpp`/`EfiVfrParser.cpp` with the antlr/dlg it just built; on fresh macOS CI checkouts that step is flaky (Codemagic 6b2fb0a8, 6b306b77, 6b37a3d5, 6b37b22a: truncated/NUL-padded `VfrLexer.cpp`, missing `VfrLexer::stNNN`). Build antlr/dlg first and mark the shipped generated files newer so make keeps them. |

## Apply to a Clean `UniXNU/UniXNU` Checkout

```bash
cd ../UniXNU
git checkout 137740473de6ce9026484f69eb3c5d1703cf77ee
git apply ../UniXNU-tb371fc-hajimi/patches/unixnu-core/*.patch
python3 scripts/unixnu/test_bootimg.py -v
```

All five applied cleanly to `13774047` on 2027-01-02. `package.yml` runs the
same `git apply` before `scripts/package.sh --check`, so a patch that stops
applying fails the workflow at the check step, before any compiler runs.

## Submitting Upstream to `UniXNU/UniXNU`

Each file carries standard `From:` / `Subject:` headers and can be imported
directly onto a fork of `UniXNU/UniXNU` via `git am`:

```bash
git am ../UniXNU-tb371fc-hajimi/patches/unixnu-core/*.patch
```
