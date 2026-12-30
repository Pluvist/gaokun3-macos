# SPDX-License-Identifier: BSD-2-Clause-Patent
"""Offline source invariants. This is not SDK type checking."""
from pathlib import Path
import re


def check(source):
    source = re.sub(r"(?m)^\s*//[^\n]*", "", source)
    symbols = re.findall(r"\bAVCaptureDevice\.(\w+)", source)
    assert set(symbols) == {"DiscoverySession", "userPreferredCamera", "systemPreferredCamera"}
    audit, change = source.split("private func change(restore: Bool) throws")
    assert "AVCaptureDevice.systemPreferredCamera" in audit
    assert "systemPreferredCamera" not in change and not re.search(r"\bJournal\s*[.(]", audit)
    assert re.findall(r"AVCaptureDevice\.(\w+)\s*=(?!=)", source) == ["userPreferredCamera"]
    assert 'case [], ["--audit"]: Inventory().audit()' in source
    assert 'case ["--prefer-front"]: try change(restore: false)' in source
    assert 'case ["--restore"]: try change(restore: true)' in source
    assert "gkClaims(role, id, $0.uniqueID, $0.modelID)" in source
    assert "gkEligible(role, claims.count," in source
    assert 'guard let device = pinned(role)' in audit
    assert 'gkEndpointLabel(role, UInt32(truncatingIfNeeded: device.transportType))' in audit
    assert 'print("front:", endpointLabel(GKFront))' in audit
    assert 'print("rear:", endpointLabel(GKRear))' in audit
    sequence = ["let current = AVCaptureDevice.userPreferredCamera", "let choice = gkChoose(",
                "try journal.beginPrefer(", "let fresh = Inventory()",
                "fresh.matches(AVCaptureDevice.userPreferredCamera, before)", "guard gkReady(",
                "AVCaptureDevice.userPreferredCamera = target", "let after = Inventory()",
                "let observed = AVCaptureDevice.userPreferredCamera", "gkAfterWrite(",
                "try journal.finish(step)"]
    pos = [change.index(s) for s in sequence]
    assert pos == sorted(pos)
    for token in ("localizedName", "AVCaptureSession", "requestAccess", "AVCaptureDeviceInput",
                  "startRunning", "OSSystemExtension", "CMIOExtensionProvider"):
        assert token not in source


if __name__ == "__main__":
    source = (Path(__file__).resolve().parents[1] / "tools/camera/select.swift").read_text("utf-8")
    check(source)
    mutations = [
        ("userPreferredCamera = target", "systemPreferredCamera = target"),
        ("let current = AVCaptureDevice.userPreferredCamera", "let current = AVCaptureDevice.systemPreferredCamera"),
        ("claims.count", "1"), ("guard gkReady(", "guard bypass("),
        ("try journal.finish(step)", "try journal.finish(GKPublish)"),
        ("Inventory().audit()", "try change(restore: false)"),
        ("$0.modelID", "$0.localizedName"),
        ("device.transportType", "0x626c746e"),
        ("endpointLabel(GKFront)", '"GK3Front (built-in)"'),
        ("endpointLabel(GKRear)", "endpointLabel(GKFront)"),
        ("let device = pinned(role)", "let device = devices.first"),
    ]
    for old, new in mutations:
        assert old in source
        try:
            check(source.replace(old, new))
        except (AssertionError, ValueError):
            continue
        raise AssertionError(f"undetected mutation: {old}")
    print(f"CAMMAC Swift source invariants passed, {len(mutations)} negative controls rejected")
