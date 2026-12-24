// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

package io.github.adswill.onair.ui.panels

import android.webkit.WebResourceRequest
import android.webkit.WebResourceResponse
import android.webkit.WebSettings
import android.webkit.WebView
import android.webkit.WebViewClient
import androidx.compose.foundation.background
import androidx.compose.foundation.layout.Column
import androidx.compose.foundation.layout.Row
import androidx.compose.foundation.layout.Spacer
import androidx.compose.foundation.layout.fillMaxSize
import androidx.compose.foundation.layout.height
import androidx.compose.foundation.layout.padding
import androidx.compose.material3.Text
import androidx.compose.runtime.Composable
import androidx.compose.runtime.LaunchedEffect
import androidx.compose.runtime.getValue
import androidx.compose.runtime.mutableStateOf
import androidx.compose.runtime.remember
import androidx.compose.runtime.setValue
import androidx.compose.ui.Modifier
import androidx.compose.ui.res.stringResource
import androidx.compose.ui.unit.dp
import androidx.compose.ui.viewinterop.AndroidView
import androidx.compose.ui.window.Dialog
import androidx.compose.ui.window.DialogProperties
import io.github.adswill.onair.LocalPalette
import io.github.adswill.onair.PanelButton
import io.github.adswill.onair.R
import io.github.adswill.onair.SectionLabel
import io.github.adswill.onair.engine.DrmWebsite
import io.github.adswill.onair.ui.ReceiverViewModel
import kotlinx.coroutines.delay

private const val POLL_MS = 2000L
private const val ORIGIN = "https://" + DrmWebsite.HOST
private val headers = mapOf(
    "Cache-Control" to "no-store",
    "X-Content-Type-Options" to "nosniff",
    "Content-Security-Policy" to "default-src 'none'; img-src $ORIGIN; style-src $ORIGIN 'unsafe-inline'; " +
        "base-uri 'none'; form-action 'none'; frame-ancestors 'none'; sandbox",
)

// Never delegate a missing resource to the network. Only a user tap may change the main page.
private class BroadcastClient(@Volatile var site: DrmWebsite) : WebViewClient() {
    override fun shouldInterceptRequest(view: WebView, request: WebResourceRequest): WebResourceResponse {
        val file = site.resource(request.url.toString())
        if (file == null || request.method != "GET" || request.isForMainFrame && file.mime != "text/html") {
            return WebResourceResponse("text/plain", "utf-8", 404, "Not received", headers, null)
        }
        return WebResourceResponse(file.mime, file.encoding, 200, "OK", headers, file.bytes.inputStream())
    }

    override fun shouldOverrideUrlLoading(view: WebView, request: WebResourceRequest): Boolean =
        !request.isForMainFrame || !request.hasGesture() || request.method != "GET" ||
            site.resource(request.url.toString())?.mime != "text/html"
}

@Composable
internal fun BroadcastWebsite(vm: ReceiverViewModel) {
    var snapshot by remember(vm) { mutableStateOf<DrmWebsite?>(null) }
    var open by remember(vm) { mutableStateOf(false) }
    LaunchedEffect(vm) {
        while (true) {
            snapshot = vm.drmWebsite(snapshot)
            if (snapshot?.home == null) open = false
            delay(POLL_MS)
        }
    }
    val site = snapshot ?: return
    Spacer(Modifier.height(12.dp))
    SectionLabel(stringResource(R.string.drm_bws))
    val status = if (site.expected > 0) stringResource(R.string.drm_epg_progress, site.received, site.expected)
        else stringResource(R.string.drm_bws_files, site.received)
    Text(status, color = LocalPalette.current.text)
    val home = site.home
    PanelButton(stringResource(if (home == null) R.string.drm_bws_waiting else R.string.drm_bws_open),
        enabled = home != null) { open = true }
    if (open && home != null) WebsiteDialog(site, home) { open = false }
}

@Composable
private fun WebsiteDialog(site: DrmWebsite, home: String, close: () -> Unit) {
    val client = remember { BroadcastClient(site) }
    var browser by remember { mutableStateOf<WebView?>(null) }
    Dialog(onDismissRequest = close, properties = DialogProperties(usePlatformDefaultWidth = false)) {
        Column(Modifier.fillMaxSize().background(LocalPalette.current.panel)) {
            Row(Modifier.padding(6.dp)) {
                PanelButton(stringResource(R.string.drm_back)) {
                    browser?.let { if (it.canGoBack()) it.goBack() else close() }
                }
                PanelButton(stringResource(R.string.drm_bws_home)) { browser?.loadUrl(DrmWebsite.url(home)) }
                PanelButton(stringResource(R.string.drm_bws_close), onClick = close)
            }
            AndroidView(
                modifier = Modifier.fillMaxSize(),
                factory = { context ->
                    WebView(context).apply {
                        settings.apply {
                            javaScriptEnabled = false
                            allowFileAccess = false
                            allowContentAccess = false
                            blockNetworkLoads = true
                            cacheMode = WebSettings.LOAD_NO_CACHE
                            setSupportMultipleWindows(false)
                        }
                        webViewClient = client
                        setDownloadListener { _, _, _, _, _ -> }
                        browser = this
                        loadUrl(DrmWebsite.url(home))
                    }
                },
                update = {
                    if (client.site !== site) {
                        client.site = site
                        if (it.url?.let(site::resource) != null) it.reload() else it.loadUrl(DrmWebsite.url(home))
                    }
                },
                onRelease = { browser = null; it.destroy() },
            )
        }
    }
}
