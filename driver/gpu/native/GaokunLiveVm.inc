// Included in the staged NativeAdrenoVm class, under its existing driver gate.
// The first allocation window belongs to the compositor. No new source PTEs.
#if GK3_MAIN
IOReturn installScanPair(bool ubwcFull=false);
#endif
// Validate one non-coherent mapping for a specific CPU attribute on every
// access. A normal WB CPU view must still run full software maintenance.
// No change of PTE, cache policy or ownership. Only the current producer
// may still have a job pin, never another VM reference or a partial span.
using PanelCheck=bool (*)(const NativeAdrenoMemory *);
private:
// Both callers just resolved h and va under the same gate. Validate the
// current mapping once, without repeating the handle and alias lookups.
bool panelWcAt(const Mapping *m,uint64_t va,uint64_t bytes,PanelCheck check) {
    if(!check || !writeCombinedTrusted() ||
       bytes!=2560u*1600*8 || !gkproof::frameAddress(va,bytes))return false;
    if(m->permissions!=3 || m->coherent ||
       m->writeback || m->shareability!=2 || !m->spans || m->spans!=m->mapped_spans ||
       m->jobs>1 || !m->memory || !mappingIsolated(size_t(m-mappings_)))return false;
    const auto *mem=m->memory;
    return mem->imported() && !mem->readOnly() && !mem->quarantined() && mem->bytes()==bytes &&
           mem->spanCount()==m->spans && mem->deviceReferences()==1u+m->jobs && check(mem);
}
public:
bool panelWc(uint64_t h,uint64_t va,uint64_t bytes,PanelCheck check) {
    if(!check || !attached_ || poisoned_ || !h)return false;
    const auto *m=find(h);
    return m && m->handle==h && m->iova==va && panelWcAt(m,va,bytes,check);
}
#if GK3_MAIN || defined(GK3_PACKED_TEST)
// Only called with g.lock held. A remap, quarantine, changed memory
// attribute or different VM handle invalidates the prior recognition.
bool panelMapping(uint64_t h,uint64_t va,uint64_t bytes,uint64_t *stamp,bool publish,
                  PanelCheck check=nullptr,PanelCheck software=nullptr,bool *usesSoftware=nullptr) {
    if(!attached_ || poisoned_ || !stamp || !h || !va)return false;
    auto *m=find(h);
    if(!m || m->handle!=h || m->iova!=va)return false;
    // The previous, completed rotation determines which proof to repeat.
    // An attribute transition cannot inherit a WC ticket, or vice versa.
    const bool synced=publish ? software!=nullptr : m->panelSoftware;
    if(m->coherent) {
        if(synced || !m->memory || (m->permissions&3u)!=3u || !m->memory->imported() ||
           m->memory->quarantined() || m->memory->bytes()!=bytes ||
           !mappingIsolated(size_t(m-mappings_)))return false;
    } else if(!panelWcAt(m,va,bytes,synced?software:check))return false;
    if(publish) {
        m->panelSoftware=synced;
        m->panelUs=*stamp;
    }
    else *stamp=m->panelUs;
    if(usesSoftware)*usesSoftware=synced && m->panelUs!=0;
    return m->panelUs!=0;
}
#endif
bool coherentOutput(uint64_t handle) const {
    if(!handle || poisoned_)return false;
    for(size_t n=0;n<high_;n++)
        if(mappings_[n].handle==handle)return mappings_[n].coherent;
    return false;
}
private:
// Gate-protected hints for repeated checks and alternating surfaces. No
// pointer, handle, page identity or cache policy survives the gate drop.
size_t sourceSlot_=SIZE_MAX, previousSourceSlot_=SIZE_MAX;
public:
template<class Matches>
bool compositorSource(uint64_t first,uint64_t limit,size_t bytes,Matches matches,
                      uint64_t &va,uint64_t &handle,bool &coherent) {
    if (!attached_ || poisoned_ || limit<=first || !bytes || bytes>limit-first) return false;
    auto select=[&](size_t n) {
        const auto &m=mappings_[n];
        if (!m.handle || !m.memory || !(m.permissions&ArmSmmu4KRead) ||
            m.iova<first || m.iova>limit-bytes || m.memory->quarantined() ||
            !m.memory->imported() || m.memory->bytes()<bytes) return false;
        if (!matches(m.memory->spans(),m.memory->spanCount())) return false;
        va=m.iova;
        handle=m.handle;
        coherent=m.coherent;
        if (n!=sourceSlot_) {
            previousSourceSlot_=sourceSlot_;
            sourceSlot_=n;
        }
        return true;
    };
    // All callers compare every physical page with samePages(). Two hits
    // must therefore alias. Only a currently isolated mapping can safely
    // win ahead of the ordered scan, even if its slot was just recycled.
    auto isolated=[&](size_t n) {return n<high_ && mappingIsolated(n)?n:high_;};
    const size_t recent=isolated(sourceSlot_);
    if (recent<high_ && select(recent))return true;
    const size_t previous=isolated(previousSourceSlot_);
    if (previous<high_ && select(previous))return true;
    // Aliased or unindexed slots retain their original first-match order.
    // Avoid repeating a late page mismatch within this gate hold.
    for (size_t n=0;n<high_;++n)
        if (n!=recent && n!=previous && select(n))return true;
    return false;
}
// Kernel-private mappings outside the user aperture (e.g. LivePanel's
// rotation IB/LUT and scratch outputs) maintain their own DMA coherency
// around kernel submissions; user submits never access them.
bool markKernelManaged(uint64_t h) {
    if(!attached_ || poisoned_ || !h)return false;
    auto *m=find(h);
    if(!m || m->handle!=h || !m->memory || m->memory->imported() ||
       m->iova<gkproof::isolatedEnd)return false;
    m->kernelManaged=true;
    return true;
}
