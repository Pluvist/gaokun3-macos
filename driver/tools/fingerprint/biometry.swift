// SPDX-License-Identifier: BSD-2-Clause-Patent
// A local test of Apple's public biometric policy. Never grants system access.
import Foundation
import LocalAuthentication
import IOKit

func hint(_ id: String) -> Bool {
    guard let match = IOServiceNameMatching(id) else { return false }
    let entry = IOServiceGetMatchingService(kIOMainPortDefault, match)
    guard entry != IO_OBJECT_NULL else { return false }
    IOObjectRelease(entry)
    return true
}

func state(_ type: LABiometryType, _ ready: Bool, _ error: NSError?) -> String {
    if ready { return type == .touchID ? "touch_id_ready" : "other_or_unknown" }
    guard let e = error, e.domain == LAError.errorDomain else { return "unknown" }
    switch e.code {
    case LAError.biometryNotAvailable.rawValue: return "unavailable"
    case LAError.biometryNotEnrolled.rawValue: return "not_enrolled"
    case LAError.biometryLockout.rawValue: return "locked"
    case LAError.passcodeNotSet.rawValue: return "passcode_not_set"
    case LAError.notInteractive.rawValue: return "not_interactive"
    default: return "unknown"
    }
}

let args = CommandLine.arguments.dropFirst()
guard args.count <= 1, ["--audit", "--verify", "--self-test"].contains(args.first ?? "--audit") else {
    print("Usage: gk3-biometry [--audit | --verify | --self-test]")
    exit(64)
}
if args.first == "--self-test" {
    precondition(state(.touchID, true, nil) == "touch_id_ready")
    precondition(state(.none, true, nil) != "touch_id_ready")
    precondition(state(.touchID, false, nil) == "unknown")
    for (error, expected) in [(LAError.Code.biometryNotAvailable,"unavailable"),
                              (.biometryNotEnrolled,"not_enrolled"), (.biometryLockout,"locked"),
                              (.notInteractive,"not_interactive"), (.passcodeNotSet,"passcode_not_set")] {
        precondition(state(.touchID,false,NSError(domain: LAError.errorDomain, code:error.rawValue)) == expected)
        precondition(state(.touchID,false,NSError(domain:"other",code:error.rawValue)) == "unknown")
    }
    print("PASS biometric policy reporting, no prompt")
    exit(0)
}
let fte = hint("FTE7001"), gdix = hint("GDIX5125")
let registry = fte && gdix ? "ambiguous" : fte ? "FTE7001" : gdix ? "GDIX5125" : "unknown"
print("registry_name_hint=\(registry)")
let context = LAContext()
context.localizedFallbackTitle = ""
context.touchIDAuthenticationAllowableReuseDuration = 0
let policy = LAPolicy.deviceOwnerAuthenticationWithBiometrics
var why: NSError?
let ready = context.canEvaluatePolicy(policy, error: &why)
let status = state(context.biometryType, ready, why)
print("touch_id_type=\(context.biometryType == .touchID ? 1 : 0) policy=\(status)")
guard args.first == "--verify" else { exit(0) }
// An explicit, one-shot system prompt only. No credential or template storage.
guard status == "touch_id_ready" else { print("verify=unavailable"); exit(2) }
context.evaluatePolicy(policy, localizedReason: "测试这台设备的系统 Touch ID。此操作不会解锁电脑或更改登录设置。") { ok, error in
    DispatchQueue.main.async {
        if ok && error == nil {
            print("verify=system_policy_passed")
            exit(0)
        }
        print("verify=failed_or_cancelled")
        exit(3)
    }
}
DispatchQueue.main.asyncAfter(deadline: .now() + 45) {
    context.invalidate()
    print("verify=timeout")
    exit(4)
}
dispatchMain()
