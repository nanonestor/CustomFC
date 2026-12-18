# CustomFC notes

## Do not commit
- `decompiled/` is generated output of the installed game DLLs. It is git-ignored and must never be added to a commit or push.
- `bin/`, `obj/`, and local `*.csproj.user` overrides are also ignored.

## Refreshing the decompiled game source
- Run `tools\Refresh-Decompiled.ps1` (defaults to the installed `KSA.dll`).
- Output goes to `decompiled\KSA\`, with `decompiled\VERSION.txt` recording the game version.
- Requires `ilspycmd` (`dotnet tool install --global ilspycmd`).
- Decompiled files are the source of truth for the installed build. `KSA-source` may be newer.

## Build notes
- The mod compiles against the installed game DLL, so API names must match the installed version (2026.12.7.6067 at last check).
- Close the game before building, since the build copies the DLL into the mods folder.
