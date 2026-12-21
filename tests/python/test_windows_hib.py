# SPDX-License-Identifier: MIT
"""Windows hibernation (S4) on T8142: the winhib=1 opt-in (src/payload.c, src/hv/windows/hv.c,
src/nvme.c).

A winhib=1 boot must:

  H1  place guest RAM at a fixed offset from the start of RAM, so the memory map Windows saved
      in the image is the one it finds at resume.  If aura's heap reaches past that offset the
      window moves up as before (and the boot says so); it never moves down into aura;
  H2  publish /chosen/aura,windows-hiber-write-v1 = 1, which lets Mu's NAND driver write the
      Windows volume so winresume can mark the image used (without it every boot resumes the
      same image);
  H3  shut the guest's NVMe controller down (CC.SHN) before SYSTEM_OFF or any reset, so the
      image just written is on the media.  T8142's ANS keeps its NVMe registers in reg[9]
      (split secure BAR), not reg[3].

Without winhib=1 nothing changes: no marker, the usual placement, and no T8142 controller
shutdown.  Source rules; nothing here touches hardware.
"""

from pathlib import Path
import re

REPO = Path(__file__).resolve().parents[2]
HV = REPO / "src/hv/windows/hv.c"


def no_comments(text):
    text = re.sub(r"/\*.*?\*/", "", text, flags=re.S)
    return re.sub(r"//[^\n]*", "", text)


def section(text, start, end):
    head = text.index(start)
    return text[head:text.index(end, head)]


def standalone():
    code = no_comments(HV.read_text())
    return section(code, "int hv_boot_windows_mu_standalone(void *mu_image, size_t mu_size)",
                   "\n}\n")


def test_winhib_is_an_esp_stage2_windows_var_that_accepts_only_one():
    payload = (REPO / "src/payload.c").read_text()
    names = section(payload, "config_names[] = {", "};")
    guarded = re.search(r"#if defined\(AURA_WINDOWS\) && defined\(ESP_STAGE2\)(.*?)#endif", names,
                        re.S)
    assert guarded and '"winhib="' in guarded.group(1)
    assert names.count('"winhib="') == 1
    code = no_comments(payload)
    m = re.search(r'IS_VAR\("winhib="\)\)\s*\{\s*(.*?)\n\s*\}', code, re.S)
    assert m
    assert "hv_windows_set_hib(val[0] == '1' && (val[1] == '\\0' || val[1] == '\\n'));" in m.group(1)


def test_h1_fixed_guest_ram_base_only_moves_up():
    hv = HV.read_text()
    assert "#define HV_WINDOWS_HIB_GUEST_OFFSET" in hv
    fn = standalone()
    block = section(fn, "if (chip_id != T8152 && hv_windows_hib_requested) {", "size_t guest_adt_size")
    assert "HV_WINDOWS_HIB_GUEST_OFFSET" in block
    assert "HV_WINDOWS_HIB_FB_SLOT" in block
    assert "guest_phys_base <= fb_slot" in block and "guest_phys_base = hib_base;" in block
    assert "hibernation withdrawn" in block
    # BGRA shadow must always be identity-mapped (IPA == PA) so hardware IOMMUs
    # like dart-disp0 DMA the exact physical shadow pages.
    fb = no_comments((REPO / "src/hv/windows/hv_fb_shadow.c").read_text())
    fb_init = section(fb, "bool hv_fb_init(struct boot_args *gba)", "\n}\n")
    assert "hv_windows_hib_fb_slot(" in fb_init
    assert "hv_map_hw((u64)hv_fb_shadow, (u64)hv_fb_shadow, size)" in fb_init
    assert "gba->video.base = (u64)hv_fb_shadow;" in fb_init
    # After the heap-based placement, before anything is laid out in the window.
    assert fn.index("heapblock_high_water() + (64UL << 20)") < fn.index(block)
    assert fn.index(block) < fn.index("u64 cursor = guest_phys_base")


def test_h2_marker_is_t8142_and_opt_in():
    hv = HV.read_text()
    assert '#define HV_WINDOWS_HIBER_WRITE_PROPERTY' in hv
    assert '"aura,windows-hiber-write-v1"' in hv
    fn = standalone()
    t8142 = section(fn, "if (chip_id == T8142) {", "if (n1_ok")
    gate = t8142.index("if (hv_windows_hib_active) {")
    assert gate < t8142.index("HV_WINDOWS_HIBER_WRITE_PROPERTY")
    rest = fn[fn.index("if (n1_ok"):]
    assert "HV_WINDOWS_HIBER_WRITE_PROPERTY" not in rest


def test_h3_guest_nvme_shutdown_on_t8142_winhib_only():
    code = no_comments(HV.read_text())
    gate = section(code, "bool hv_guest_nvme_reset_close(void)", "\n}\n")
    assert "chip_id == T8142" in gate
    assert "if (!owns || !hv_windows_entered)" in gate
    off = section(code, "static void hv_windows_standalone_power_off(void)", "\n}\n")
    assert off.index("hv_guest_nvme_reset_close()") < off.index("SMC_MBSE_OFF1")
    reset = no_comments((REPO / "src/utils.c").read_text())
    reset = section(reset, "void flush_and_reboot(void)", "\n}\n")
    assert reset.index("hv_ahci_nvme_reset_close()") < reset.index("hv_guest_nvme_reset_close()")
    assert reset.index("hv_guest_nvme_reset_close()") < reset.index("reboot();")


def test_h3_split_secure_bar_uses_reg9():
    nvme = no_comments((REPO / "src/nvme.c").read_text())
    fn = section(nvme, "bool nvme_guest_controller_shutdown(void)", "\n}\n")
    assert 'adt_getprop(adt, node, "nvme-secure-bar", &secure_len)' in fn
    assert 'adt_is_compatible(adt, node, "iop,ascwrap-v6")' in fn
    assert '"reg", split ? 9 : 3, &base, &size' in fn
    # T8152's single-window secure layout is still refused.
    assert 'adt_get_property(adt, node, "nvme-secure-reg-layout")' in fn
    # Same rule as nvme_init() and the cold handoff.
    assert nvme.count('split ? 9 : 3') == 2
