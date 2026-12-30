// SPDX-License-Identifier: BSD-2-Clause-Patent
// SC8280XP PCIe4 Wi-Fi worker loop with DesignWare MSI IRQ (SPI 141) and instant TX wakeup.
    nw_wifi_set_platform(&platform);
    int err = serviceStart();
    if (!err && gaokun_ath_healthy()) err = nw_wifi_start(&platform, &board);
    if (err || !gaokun_ath_healthy()) { gaokun_ath_fail(err ? err : EIO); return; }
    // Raise the DMA buffer recycle pool from Ath12kWifi's 1 MiB default to 4 MiB
    // so ath11k's RXDMA refill and TX bursts recycle in O(1) without letting
    // cached small TX blocks push gMem.count near Gts8WifiStack's 16384 kBlocks cap.
    nw_wifi_buffer_pool_configure(4U * 1024U * 1024U);
    uint32_t wifiIrq = 1;
    PE_parse_boot_argn("gaokun-wifi-irq", &wifiIrq, sizeof wifiIrq);
    int msiRc = 0;
    if (wifiIrq) {
        msiRc = msiAttach();
        const auto snap = gMsi.snapshot();
        IOLog("GK3WIFI-MSI spi=%u st=%u rc=%d\n", kMsiSpi, snap.state, msiRc);
    }
    constexpr uint64_t kSliceNs = 2000000;
    uint64_t slice = nowNs(), next = 0, nextDiag = 0;
    bool net = false;
    unsigned gw = 0;
    const bool early = PE_parse_boot_argn("gw", &gw, sizeof gw) && gw == 1;
    gaokun_wifi_boot::Discovery discovery{};
    while (gaokun_ath_healthy()) {
        int busy = nw_wifi_step();
        auto stage = nw_wifi_stats.stage;
        if (stage >= 4 && !net && sheng_ethernet_ifnet()) {
            nw_wifi_status status{};
            nw_wifi_status_get(&status);
            if (!gaokun_ath_bind(status.mac)) {
                msiQuiesce();
                gaokun_ath_fail(ENXIO);
                return;
            }
            publishAddress(status.mac);
            sheng_wifi_net_start(status.mac);
            net = true;
        }
        // The platform's nowMs() is nowNs() / 1000000. Share the sample
        // with the preemption check on a busy pass.
        uint64_t tick = nowNs();
        const uint64_t now = tick / 1000000;
        const bool report = now >= next;
        if (report) {
            next = now + 500;
            bool service;
            IOLockLock(gClientLock);
            service = gClient != nullptr;
            IOLockUnlock(gClientLock);
            if (early && net && !discovery.done) {
                nw_wifi_status state{};
                nw_wifi_status_get(&state);
                const auto action = discovery.step(now, net, service, state.state == NW_STA_IDLE,
                                                   nw_wifi_stats.scans, nw_wifi_bss_count() > 0);
                if (action == gaokun_wifi_boot::Discovery::Ready) {
                    gaokun_wifi_power_ready();
                    printf("GK3WIFI ready event\n");
                } else if (action == gaokun_wifi_boot::Discovery::Scan) {
                    const int rc = nw_wifi_scan(nullptr, 0);
                    if (!rc) busy = 1; // Process the queued scan on the next pump.
                    printf("GK3WIFI discovery rc=%d\n", rc);
                }
            }
            gaokun_ath_report(stage, nw_wifi_stats.last_err, nw_wifi_stats.scans,
                nw_wifi_stats.bss_seen, nw_wifi_stats.frames, gMem.peak,
                unsigned(net) | (unsigned(service) << 1));
            // The execution environment read can mark the radio unhealthy
            // (RDDM or link loss). Quiesce before diagnostics or another wait.
            if (!gaokun_ath_healthy()) break;
            if (now >= nextDiag) {
                nextDiag = now + 5000;
                nw_wifi_status st{};
                nw_wifi_status_get(&st);
                const auto snap = gMsi.snapshot();
                char msiInfo[128];
                snprintf(msiInfo, sizeof msiInfo,
                         "irq=%u live=%u rc=%d cnt=%u bits=%x fb=%u tx=%u00k rssi=%d",
                         unsigned(snap.state == gaokun_wifi_msi::Active), unsigned(snap.live),
                         msiRc, snap.count, snap.bits, snap.fallbackPolls,
                         unsigned(st.tx_rate_100kbps), int(st.signal_dbm));
                if (auto *plat = IOService::getPlatform()) {
                    // Counts only. Do not publish names, addresses or raw frames.
                    char scanInfo[160];
                    snprintf(scanInfo, sizeof scanInfo,
                             "stage=%u net=%u ctl=%u state=%u scans=%u held=%d tries=%u err=%d",
                             unsigned(stage), unsigned(net), unsigned(service), unsigned(st.state),
                             unsigned(nw_wifi_stats.scans), net ? nw_wifi_bss_count() : -1,
                             discovery.attempts, int(nw_wifi_stats.last_err));
                    if (auto *s = OSString::withCString(scanInfo)) {
                        plat->setProperty("GaokunWifiScan", s);
                        s->release();
                    }
                    if (auto *s = OSString::withCString(msiInfo)) {
                        plat->setProperty("GaokunWifiMsi", s);
                        s->release();
                    }
                    nw_buffer_stats bs{};
                    nw_wifi_buffer_stats_get(&bs);
                    char rxState[128]{};
                    nw_wifi_rx_state(rxState, sizeof rxState);
                    char rxDiag[256];
                    snprintf(rxDiag, sizeof rxDiag,
                             "pool=%llu/%llu dma=%llu/%llu fail=%llu cache=%lluK "
                             "mem=%uK/%u/f%u | %s",
                             static_cast<unsigned long long>(bs.pool_hits),
                             static_cast<unsigned long long>(bs.pool_misses),
                             static_cast<unsigned long long>(bs.dma_allocations),
                             static_cast<unsigned long long>(bs.dma_frees),
                             static_cast<unsigned long long>(bs.allocation_failures),
                             static_cast<unsigned long long>(bs.pool_cached_bytes >> 10),
                             gMem.used >> 10, gMem.count, gMem.failures, rxState);
                    if (auto *s = OSString::withCString(rxDiag)) {
                        plat->setProperty("GaokunWifiRxDiag", s);
                        s->release();
                    }
                }
            }
        }
        unsigned requested = 1;
        const bool irqWait = !busy && gMsi.live();
        if (irqWait) {
            // A fallback sweep leaves lx_next_wait_ms capped at 1 ms.
            // Keep that cadence during firmware bring-up. Once the radio
            // is registered, use the actual work, timer and sweep deadlines.
            if (stage >= 4) nw_wifi_irq_mode(1);
            requested = nw_wifi_wait_ms(1000);
        }
        if (report || irqWait) tick = nowNs();
        if (!busy) {
            const unsigned wait = gMsi.waitBudget(tick / 1000000, requested);
            if (wait) {
                msiWait(wait);
                // A sticky TX/MSI wake can return immediately. Discount time
                // in the wait, but only a full slice away resets the budget.
                const uint64_t resumed = nowNs();
                const uint64_t paused = resumed - tick;
                slice = paused >= kSliceNs ? resumed : slice + paused;
                tick = resumed;
            }
        }
        // Work can also arrive between nw_wifi_step and nw_wifi_wait_ms.
        if (tick - slice >= kSliceNs) {
            thread_yield_to_preemption();
            slice = nowNs();
        }
    }
    msiQuiesce();
