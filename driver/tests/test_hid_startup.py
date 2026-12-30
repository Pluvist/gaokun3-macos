# SPDX-License-Identifier: BSD-2-Clause-Patent
"""Exercise login registration with delayed IOHIDFamily and AppleUSBXHCI."""
from pathlib import Path
import subprocess
import tempfile
import unittest

NATIVE = Path(__file__).resolve().parents[1] / "board/gaokun3/native"

STUBS = r'''
#include "GaokunHidStartup.h"
#include <cassert>
#include <cstring>
struct IOHIDDevice { char opaque[64]; };
static int loads, frees, constructors, buttons, missing, noToken;
static bool wrongSize, postFailed, noSymbol;
static unsigned ready;
static int *bindingLock;
static int *IOLockAlloc() { static int lock; return &lock; }
static struct { const char *name; } g_kernel_kmod_info{"kernel"};
static void OSKextLoadKextWithIdentifier(const char *id) {
    assert(!strcmp(id,"com.apple.iokit.IOHIDFamily")); ++loads;
}
struct OSSymbol {
    static OSSymbol *withCString(const char *s) {
        assert(!strcmp(s,"IOHIDDevice"));
        static OSSymbol sym;
        return noSymbol?nullptr:&sym;
    }
};
static void OSSafeReleaseNULL(OSSymbol *&p) { if(p)++frees; p=nullptr; }
struct OSMetaClass {
    static OSMetaClass *getMetaClassWithName(OSSymbol *) {
        static OSMetaClass cls;
        return loads<=missing?nullptr:&cls;
    }
    unsigned getClassSize() { return sizeof(IOHIDDevice)+unsigned(wrongSize); }
    static void *preModLoad(const char *) { return loads<=noToken?nullptr:&constructors; }
    static int postModLoad(void *token) {
        assert(token==&constructors && constructors==1);
        return postFailed;
    }
};
static void initBoardHid() { assert(!constructors); ++constructors; }
'''
EXERCISE = r'''
static void test(int attempts,int init,bool expected) {
    loads=frees=constructors=buttons=0; ready=0;
    gkhid::Startup login;
    for(unsigned i=0;i<30;++i) {
        assert(login.allowUsb(0) && login.allowUsb(2));
        assert(login.allowUsb(1)==bool(ready));
        login.step(gaokun_input_init,[]{ assert(ready); ++buttons; });
    }
    assert(!login.waiting() && login.allowUsb(1)==expected);
    assert(loads==attempts && login.attempts==unsigned(attempts));
    assert(frees==(noSymbol?0:attempts));
    assert(constructors==init && buttons==int(expected) && ready==unsigned(expected));
}
int main() {
    test(1,1,true);
    missing=3; test(4,1,true);
    missing=4; test(4,0,false);
    missing=1; noToken=2; test(3,1,true);
    missing=0; noToken=10; test(4,0,false);
    noToken=0; noSymbol=true; test(4,0,false);
    noSymbol=false; wrongSize=true; test(1,0,false);
    wrongSize=false; postFailed=true; test(1,1,false);
}
'''


USB_STUBS = r'''
#include <cassert>
#include <cstring>
struct AppleUSBXHCI { char opaque[64]; };
static unsigned loads, elapsed, available, constructors, releases;
static int phase, reason;
static bool wrongSize, postFailed;
static struct { const char *name; } g_kernel_kmod_info{"kernel"};
static void stage(int p,int rc=0){phase=p;reason=rc;}
static void OSKextLoadKextWithIdentifier(const char *id){
    assert(!strcmp(id,"com.apple.driver.usb.AppleUSBXHCI") && !loads);
    ++loads;
}
[[maybe_unused]] static void IOSleep(unsigned ms){
    assert(!constructors && ms && elapsed+ms<=5000);
    elapsed+=ms;
}
struct OSSymbol {
    static OSSymbol *withCString(const char *s){
        assert(!strcmp(s,"AppleUSBXHCI"));
        static OSSymbol sym;
        return &sym;
    }
};
static void OSSafeReleaseNULL(OSSymbol *&p){assert(p);++releases;p=nullptr;}
struct OSMetaClass {
    static OSMetaClass *getMetaClassWithName(OSSymbol *){
        static OSMetaClass parent;
        assert(loads==1 && !constructors && !releases);
        return elapsed>=available?&parent:nullptr;
    }
    unsigned getClassSize(){return sizeof(AppleUSBXHCI)+unsigned(wrongSize);}
    static void *preModLoad(const char *){return &constructors;}
    static int postModLoad(void *token){
        assert(token==&constructors && constructors==1);
        return postFailed;
    }
};
static void gaokun_cover_classes(){assert(!constructors);++constructors;}
static bool publishClasses([[maybe_unused]] bool host){
'''
USB_EXERCISE = r'''
    return true;
}
static void test(bool host,unsigned delay,bool expected,unsigned init,int rc){
    available=delay;
    elapsed=constructors=loads=releases=0;
    phase=1;
    reason=0;
    assert(publishClasses(host)==expected);
    assert(loads==1 && releases==1 && constructors==init && reason==rc);
    assert(phase==(expected?2:rc?-1:1));
    if(!host || !delay)assert(!elapsed);
}
int main(){
    test(true,0,true,1,0);
    test(true,1,true,1,0);
    test(true,5000,true,1,0);
    test(true,5001,false,0,-202);
    test(false,1,false,0,-202);
    test(false,0,true,1,0);
    wrongSize=true; test(true,0,false,0,-202);
    wrongSize=false; postFailed=true; test(true,1,false,1,0);
}
'''


class HidStartup(unittest.TestCase):
    def compile_and_run(self, code):
        with tempfile.TemporaryDirectory() as folder:
            test = Path(folder) / "registration.cpp"
            test.write_text(code, encoding="utf-8")
            exe = test.with_suffix("")
            subprocess.run(["clang++", "-std=c++17", "-Wall", "-Wextra", "-Werror",
                            "-O1", "-I", NATIVE, test, "-o", exe], check=True)
            subprocess.run([exe], check=True)

    def test_delayed_registration(self):
        source = (NATIVE / "GaokunBoardHid.cpp").read_text(encoding="utf-8")
        begin = source.index('extern "C" gkhid::Registration gaokun_input_init()')
        end = source.index("\n}", begin) + 2
        self.compile_and_run(STUBS + source[begin:end] + EXERCISE)

    def test_delayed_usb_parent(self):
        source = (NATIVE / "GaokunCover.cpp").read_text(encoding="utf-8")
        begin = source.index('    (void)OSKextLoadKextWithIdentifier("com.apple.driver.usb.AppleUSBXHCI")')
        end = source.index("    if(host) {", source.index("    stage(2);", begin))
        self.compile_and_run(USB_STUBS + source[begin:end] + USB_EXERCISE)


if __name__ == "__main__":
    unittest.main()
