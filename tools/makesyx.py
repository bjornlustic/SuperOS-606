Import("env")
import os, sys, subprocess

sys.path.insert(0, os.path.join(env["PROJECT_DIR"], "tools"))
import hex2sysex

def get_git_rev():
    git_rev = subprocess.check_output(["git", "rev-parse", "--short", "HEAD"]).decode().strip()
    git_status = subprocess.check_output(["git", "status", "-s", "--untracked-files=no"]).decode()
    suffix = "dirty" if git_status else ""

    return git_rev + suffix

PAGE_SIZE = 256


def arena_base(project_dir):
    """The 606's real application ceiling, read from src/flash_store.h.

    Parsed rather than hardcoded so it cannot drift from the firmware: this is
    the same constant the running store uses to find its arena, so if one moves
    they both move.

    WHY NOT `flash_layout.report()` FROM SuperOS-USBC (CORE, f7e73f6)
    -----------------------------------------------------------------
    CORE is right that copying the arithmetic is how an off-by-one spreads, and
    the fleet's shared helper should be the one place it lives. But NEITHER of
    its two ceilings is the 606's, and the failure is not small. Measured on
    combined-rom-usb-4mhz at 0x0CBA5 (2026-08-26):

        hosts_staging=True    2906 bytes free   ceiling 0x0D700
        hosts_staging=False  74842 bytes free   ceiling 0x1F000
        the 606's truth       5210 bytes free   ceiling 0x0E000

    `hosts_staging=False` reads "the app may run up to the boot section", which
    is true on a machine whose flash arena is NOT inside the application
    region. On the 606 the pattern arena is 0x0E000..0x1E000 (64 KB, right
    through the middle), so that branch reports 69632 bytes of headroom that
    are the pattern store. A build trusting it would overrun into the arena and
    the symptom would be corrupted patterns, not a link error.

    Reported to CORE; the fix belongs in the shared file (a third case, or an
    explicit ceiling argument), not in a fifth copy of the constants here.
    Until then this repo uses its OWN constant, which is the one thing that
    cannot be wrong about this machine.
    """
    path = os.path.join(project_dir, "src", "flash_store.h")
    with open(path) as fh:
        for line in fh:
            if "FLASH_ARENA_BASE" in line and "=" in line:
                return int(line.split("=")[1].split(";")[0].strip().rstrip("UL"), 0)
    raise RuntimeError("makesyx: FLASH_ARENA_BASE not found in src/flash_store.h")


def check_headroom(app, project_dir, label):
    """REPORT the true headroom, and REFUSE an image that crosses the arena.

    Two jobs, deliberately both here (CORE/A808, 2026-08-26): reporting on
    every build is what tells you the budget BEFORE you spend it, and refusing
    at the choke is what stops a broken image being flashed. makesyx is both
    the compile step and the .syx choke on this machine, so it does both.

    PlatformIO's `Flash: N%` divides by the 128 KB PART. On this build that is
    39.8% and implies ~78 KB spare, against 5210 bytes of truth: wrong by a
    factor of 15 on the margin, in the optimistic direction.
    """
    ceiling = arena_base(project_dir)
    segs = [(s, e - 1) for s, e in app.segments()]
    # The highest segment ending at or below the ceiling. A straddling segment
    # counts, because it has already overrun and calling it healthy would be
    # the whole defect. free = ceiling - (top + 1); using ceiling - top counts
    # the top byte itself as free (CORE's off-by-one, f7e73f6).
    tops = [e for s, e in segs if s <= ceiling]
    top = max(tops) if tops else 0
    used = top + 1
    free = ceiling - used
    print("makesyx: %s app ends at 0x%05X, ceiling 0x%05X (%d, the pattern "
          "arena base): %d bytes of headroom"
          % (label, top, ceiling, ceiling, free))
    # Quote the toolchain's OWN basis (130048, the board's maximum_size: the
    # part minus the 1 KB it reserves), not 0x20000. If this line disagreed
    # with the `Flash: N%` line printed a moment earlier, a reader would have
    # to work out which of the two tools to believe, and the answer would look
    # arbitrary. It should reproduce their number exactly and then say why it
    # is the wrong question.
    print("makesyx:   PlatformIO says %.1f%% of %d, and that is the PART: it "
          "does not know the arena is at 0x%05X"
          % (100.0 * used / 130048, 130048, ceiling))
    if free < 0:
        sys.stderr.write(
            "makesyx: FATAL: the app crosses 0x%05X and runs %d bytes into the "
            "PATTERN ARENA.\n"
            "makesyx:        Flashing this would write app pages over the "
            "store. The symptom is\n"
            "makesyx:        corrupted or vanishing patterns, not a link "
            "error, so it would not\n"
            "makesyx:        be obvious. Refusing.\n" % (ceiling, -free))
        return False
    if free < 512:
        sys.stderr.write("makesyx: WARNING: under 512 bytes of real headroom "
                         "(%d).\n" % free)
    return True


# Brick-safety bound for boot-section pages carried in the .syx (same rule as
# make_service_syx.py): pages 0x1F0..0x1F3 hold the RUNNING bootloader — a
# write there bricks the device with no ISP to recover. The SPM flash service
# lives above it (0x1FE00), which is safe to write from the bootloader.
SAFE_MIN_PAGE = 0x1F4
FLASH_END_PAGE = 0x1FFFF // PAGE_SIZE

def write_pages(ih, f, first_page, last_page):
    for page in range(first_page, last_page + 1):
        data = ih.tobinarray(start=page * PAGE_SIZE, size=PAGE_SIZE)
        f.write(hex2sysex.build_sysex(page, data))

def make_syx(target, source, env):
    hex_path = str(source[0])
    out_path = str(target[0])
    print(f"makesyx: {hex_path} -> {out_path}")
    from intelhex import IntelHex
    app = IntelHex(hex_path)
    if not check_headroom(app, env["PROJECT_DIR"], env["PIOENV"]):
        env.Exit(1)
    service_hex = os.path.join(env["PROJECT_DIR"], ".pio", "build",
                               "flash-service", "firmware.hex")
    with open(out_path, "wb") as f:
        # app pages (from 0)
        write_pages(app, f, 0, app.maxaddr() // PAGE_SIZE)
        # SPM flash service pages, so one .syx install also (re)installs the
        # service — no separate service-install.syx step for MIDI users.
        if os.path.exists(service_hex):
            svc = IntelHex(service_hex)
            lo, hi = svc.minaddr() // PAGE_SIZE, svc.maxaddr() // PAGE_SIZE
            if lo < SAFE_MIN_PAGE or hi > FLASH_END_PAGE:
                sys.stderr.write(
                    "makesyx: FATAL: flash-service image spans pages "
                    "0x%X..0x%X, outside the safe boot window (>= 0x%X). "
                    "Refusing: writing the running bootloader would brick "
                    "the device.\n" % (lo, hi, SAFE_MIN_PAGE))
                env.Exit(1)
            write_pages(svc, f, lo, hi)
            print("makesyx: bundled flash service (pages 0x%X..0x%X)" % (lo, hi))
        else:
            # Not fatal -- an app-only .syx is legitimate when the service is
            # known to be installed already. But flashing one onto a board that
            # has no service leaves the store permanently dead, and that is
            # invisible from the host: the RAM pattern cache answers every
            # read-back, so pushes ack and look correct while nothing persists.
            # That cost a session to find (claim-029), so say what it means.
            sys.stderr.write(
                "makesyx: WARNING: flash-service hex missing, this .syx has NO "
                "SPM service.\n"
                "makesyx:          Flashing it will not install one, and on a "
                "board without it\n"
                "makesyx:          PATTERNS AND SETTINGS WILL SILENTLY NOT "
                "PERSIST (claim-029).\n"
                "makesyx:          Run `pio run -e flash-service` first, or "
                "check SysEx 0x46 after\n"
                "makesyx:          flashing (store_state 1 = no service).\n")
        # cmd 0x02 = execute/jump-to-app
        f.write(bytes([0xF0, hex2sysex.MFR_ID, hex2sysex.CMD_EXECUTE, 0xF7]))
    print("makesyx: wrote %d bytes" % os.path.getsize(out_path))
    make_full_hex(hex_path, out_path[:-4] + "-full.hex", env)

def make_full_hex(app_hex, out_path, env):
    # Merge the complete ISP image: this app + the MIDI bootloader + the SPM
    # flash service. ISP flashing chip-erases the whole part, so a bare app
    # hex silently removes the bootloader and the service; the -full hex is
    # the one to flash with avrdude. Runs on every app build so it can never
    # go stale; build the other two envs first:
    #   pio run -e bootloader -e flash-service -e combined
    from intelhex import IntelHex
    boot = os.path.join(env["PROJECT_DIR"], ".pio", "build", "bootloader", "firmware.hex")
    service = os.path.join(env["PROJECT_DIR"], ".pio", "build", "flash-service", "firmware.hex")
    if not os.path.exists(boot):
        print("makesyx: no bootloader hex, skipping -full.hex (pio run -e bootloader first)")
        return
    def load(path):
        h = IntelHex(path)
        h.start_addr = None   # drop ELF entry records; they differ per image
        return h
    ih = load(app_hex)
    ih.merge(load(boot))
    if os.path.exists(service):
        ih.merge(load(service))
    else:
        print("makesyx: WARNING: flash-service hex missing, -full.hex has no SPM service")
    ih.write_hex_file(out_path)
    print(f"makesyx: wrote {os.path.basename(out_path)} (app + bootloader"
          + (" + flash service)" if os.path.exists(service) else ")"))

git_rev = get_git_rev()
pioenv = env["PIOENV"]
progname = f"SuperOS-606_v%s_{pioenv}_{git_rev}" % env.GetProjectOption("custom_project_version")
syx_path = os.path.join(env["PROJECT_DIR"], f"{progname}.syx")

# Command node: always rebuild the .syx regardless of whether the .hex changed.
# AlwaysBuild marks it unconditionally out-of-date every run.
# Default adds it to the targets built by plain `pio run`.
syx = env.Command(syx_path, "$BUILD_DIR/${PROGNAME}.hex", make_syx)
env.AlwaysBuild(syx)
env.Default(syx)
