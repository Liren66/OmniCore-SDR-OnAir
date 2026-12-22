// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

package io.github.adswill.onair.ui.panels.walkdf

import android.media.AudioAttributes
import android.media.AudioFormat
import android.media.AudioTrack
import android.view.HapticFeedbackConstants
import androidx.activity.compose.rememberLauncherForActivityResult
import androidx.activity.result.contract.ActivityResultContracts
import androidx.compose.foundation.Canvas
import androidx.compose.foundation.background
import androidx.compose.foundation.layout.Arrangement
import androidx.compose.foundation.layout.Column
import androidx.compose.foundation.layout.Row
import androidx.compose.foundation.layout.fillMaxSize
import androidx.compose.foundation.layout.fillMaxWidth
import androidx.compose.foundation.layout.height
import androidx.compose.foundation.layout.padding
import androidx.compose.foundation.layout.size
import androidx.compose.foundation.rememberScrollState
import androidx.compose.foundation.verticalScroll
import androidx.compose.material3.Text
import androidx.compose.runtime.Composable
import androidx.compose.runtime.DisposableEffect
import androidx.compose.runtime.LaunchedEffect
import androidx.compose.runtime.getValue
import androidx.compose.runtime.mutableStateListOf
import androidx.compose.runtime.mutableStateOf
import androidx.compose.runtime.remember
import androidx.compose.runtime.rememberUpdatedState
import androidx.compose.runtime.setValue
import androidx.compose.ui.Alignment
import androidx.compose.ui.Modifier
import androidx.compose.ui.geometry.Offset
import androidx.compose.ui.graphics.drawscope.Stroke
import androidx.compose.ui.platform.LocalContext
import androidx.compose.ui.platform.LocalView
import androidx.compose.ui.res.stringResource
import androidx.compose.ui.semantics.contentDescription
import androidx.compose.ui.semantics.semantics
import androidx.compose.ui.text.font.FontWeight
import androidx.compose.ui.unit.dp
import androidx.compose.ui.unit.sp
import androidx.lifecycle.compose.collectAsStateWithLifecycle
import io.github.adswill.onair.CheckRow
import io.github.adswill.onair.KeyValue
import io.github.adswill.onair.Label
import io.github.adswill.onair.LocalPalette
import io.github.adswill.onair.Mono
import io.github.adswill.onair.PanelButton
import io.github.adswill.onair.PositionMap
import io.github.adswill.onair.R
import io.github.adswill.onair.SectionLabel
import io.github.adswill.onair.TypeScale
import io.github.adswill.onair.ui.AppPermission
import io.github.adswill.onair.ui.ReceiverViewModel
import io.github.adswill.onair.ui.rememberPermissionRequest
import kotlin.math.PI
import kotlin.math.cos
import kotlin.math.max
import kotlin.math.min
import kotlin.math.roundToInt
import kotlin.math.sin
import kotlinx.coroutines.Dispatchers
import kotlinx.coroutines.delay
import kotlinx.coroutines.withContext

/** The marks of the hunt (memory only, like the trail in [WalkSession]). */
private val foxMarks = mutableStateListOf<FoxMark>()

/**
 * Fox hunt: find a transmitter on foot. The tuned channel's level, big and live, with a beep that rises with it; the trail on a map
 * coloured by strength; an arrow to where a path-loss model puts the transmitter; bearings from turning in place or from the way the
 * phone points. The maths is in WalkMath.kt and FoxMath.kt, the state in [WalkSession].
 *
 * Privacy: positions stay in memory on the device; the only way out is the export the user starts. Battery: GPS and compass run only
 * while a hunt is started and this screen is open, the level is read twice a second, the model is fitted at most every 3 s off the
 * main thread. Untested on a phone.
 */
@Composable
fun FoxHuntScreen(vm: ReceiverViewModel, modifier: Modifier = Modifier) {
    val p = LocalPalette.current
    val ctx = LocalContext.current
    val view = LocalView.current
    val s = WalkSession
    @Suppress("UNUSED_VARIABLE") val ver = s.version               // re-read the lists on every change
    val t by vm.telemetry.collectAsStateWithLifecycle()
    val meters by vm.meters.collectAsStateWithLifecycle()
    val settings by vm.viewSettings.collectAsStateWithLifecycle()
    val level = t?.snrDb ?: t?.general?.levelDb
    val levelNow by rememberUpdatedState(level)
    var msg by remember { mutableStateOf<String?>(null) }
    var denied by remember { mutableStateOf(false) }
    var beep by remember { mutableStateOf(true) }
    var buzz by remember { mutableStateOf(false) }
    val askPerm = rememberPermissionRequest(ctx)

    DisposableEffect(s.running) {
        if (!s.running) return@DisposableEffect onDispose { }
        val stop = startSensors(ctx) { msg = it }
        onDispose { stop() }
    }
    LaunchedEffect(s.running) {
        while (s.running) { levelNow?.let { s.addReading(System.currentTimeMillis(), it) }; delay(500) }
    }
    LaunchedEffect(s.running) {
        var last = -1
        while (s.running) {
            val snap = s.samples
            if (snap.size != last && snap.size >= 8) { last = snap.size; s.fit = withContext(Dispatchers.Default) { fitPathLoss(snap) } }
            delay(3000)
        }
    }

    val span = levelSpan(s.samples.map { it.levelDb })
    val here = s.samples.lastOrNull()
    val shown = level ?: here?.levelDb
    val tone = if (shown != null) foxTone(shown, span.first, span.second) else FoxTone(300.0, 0.5)
    val toneNow by rememberUpdatedState(tone)
    LaunchedEffect(s.running, beep, buzz) {
        if (!s.running || (!beep && !buzz)) return@LaunchedEffect
        val beeper = if (beep) FoxBeeper() else null
        try {
            while (true) {
                val tn = toneNow
                if (buzz) view.performHapticFeedback(HapticFeedbackConstants.CLOCK_TICK)
                if (beeper != null) withContext(Dispatchers.Default) { beeper.play(tn.pitchHz) }
                delay(max(40L, (1000.0 / tn.beepsPerSec).toLong() - 60L))
            }
        } finally { beeper?.release() }
    }

    var pending by remember { mutableStateOf("") }
    val csv = rememberLauncherForActivityResult(ActivityResultContracts.CreateDocument("text/csv")) { u -> writeTo(ctx, u, pending) { msg = it } }
    val gpx = rememberLauncherForActivityResult(ActivityResultContracts.CreateDocument("application/gpx+xml")) { u -> writeTo(ctx, u, pending) { msg = it } }
    val kml = rememberLauncherForActivityResult(ActivityResultContracts.CreateDocument("application/vnd.google-earth.kml+xml")) { u -> writeTo(ctx, u, pending) { msg = it } }

    val sat = saturation(meters.clip.toDouble(), meters.adcDb.toDouble().let { if (it.isNaN()) -120.0 else it })
    Column(modifier.fillMaxSize().background(p.window).verticalScroll(rememberScrollState()).padding(12.dp), verticalArrangement = Arrangement.spacedBy(8.dp)) {
        if (!s.running && s.samples.isEmpty()) Label(stringResource(R.string.fox_why), color = p.text, size = TypeScale.SMALL)
        Row(horizontalArrangement = Arrangement.spacedBy(8.dp)) {
            PanelButton(stringResource(if (s.running) R.string.fox_pause else if (s.samples.isEmpty()) R.string.fox_start else R.string.fox_resume),
                on = s.running, modifier = Modifier.weight(1f)) {
                if (s.running) s.running = false
                else askPerm(listOf(AppPermission.LOCATION)) { r -> val ok = r[AppPermission.LOCATION] != false; denied = !ok; s.running = ok }
            }
            PanelButton(stringResource(R.string.fox_clear), modifier = Modifier.weight(1f), enabled = s.samples.isNotEmpty() || s.bearings.isNotEmpty() || foxMarks.isNotEmpty()) {
                s.clear(); foxMarks.clear(); msg = null
            }
        }
        if (denied) Label(stringResource(R.string.fox_denied), color = p.bad)
        if (shown == null) Label(stringResource(R.string.fox_no_signal), color = p.warn)
        msg?.let { Label(it, color = p.text) }

        Row(Modifier.fillMaxWidth(), verticalAlignment = Alignment.CenterVertically) {
            Column(Modifier.weight(1f)) {
                Text(if (shown != null) "%.1f".format(shown) else "--", color = if (sat == Saturation.CLIPPING) p.bad else p.text, fontFamily = Mono, fontSize = 64.sp, fontWeight = FontWeight.Bold, maxLines = 1)
                Label(stringResource(R.string.fox_strength))
            }
            Arrow(s, Modifier.size(72.dp))
        }
        when (sat) {
            Saturation.CLIPPING -> Label(stringResource(R.string.fox_sat_clip), color = p.bad)
            Saturation.NEAR -> Label(stringResource(R.string.fox_sat_near), color = p.warn)
            Saturation.OK -> {}
        }
        val tr = trend(s.samples)
        KeyValue(stringResource(R.string.fox_trend), when (tr.trend) {
            Trend.HOT -> stringResource(R.string.fox_hotter, "%.1f".format(tr.slopeDbPer10m))
            Trend.COLD -> stringResource(R.string.fox_colder, "%.1f".format(tr.slopeDbPer10m))
            Trend.FLAT -> stringResource(R.string.fox_flat)
            Trend.UNKNOWN -> stringResource(R.string.fox_walk)
        })
        Estimate(s)
        KeyValue(stringResource(R.string.fox_position), stringResource(R.string.fox_gps, if (s.lastAcc < 900) "%.0f m".format(s.lastAcc) else "--", s.heading?.let { "%.0f".format(it) } ?: "--"))

        val mod = Modifier.fillMaxWidth().height(300.dp)
        val snap = s.samples; val marks = foxMarks.toList(); val lines = s.bearings.toList(); val fit = s.fit; val la = s.lastLat; val lo = s.lastLon
        if (settings.mapConsent == 1 && here != null) {
            PositionMap(emptyList(), null, { }, settings.mapConsent, vm::setMapConsent, mod,
                overlay = { toScreen -> drawWalk(p, snap, fit, lines, marks, la, lo, toScreen) }, homeOverride = here.lat to here.lon, startZoom = 17f)
        } else {
            WalkPlate(snap, fit, lines, marks, la, lo, mod.background(p.plate))
            if (settings.mapConsent != 1) PanelButton(stringResource(R.string.fox_show_map), modifier = Modifier.fillMaxWidth()) { vm.setMapConsent(1) }
        }
        PanelButton(stringResource(R.string.fox_mark), modifier = Modifier.fillMaxWidth(), enabled = s.samples.isNotEmpty()) {
            strongest(s.samples)?.let { foxMarks.add(FoxMark(it.tMs, it.lat, it.lon, it.levelDb)); msg = ctx.getString(R.string.fox_marked) }
        }

        SectionLabel(stringResource(R.string.fox_turn))
        Label(stringResource(R.string.fox_turn_help))
        Row(horizontalArrangement = Arrangement.spacedBy(8.dp)) {
            PanelButton(if (s.sweeping) stringResource(R.string.fox_turn_end, s.sweepCount) else stringResource(R.string.fox_turn_start),
                on = s.sweeping, modifier = Modifier.weight(1f), enabled = s.running) {
                if (!s.sweeping) s.startSweep()
                else msg = s.endSweep()?.let { ctx.getString(R.string.fox_bearing, it.bearingDeg.roundToInt(), it.beamWidthDeg.roundToInt()) } ?: ctx.getString(R.string.fox_bearing_fail)
            }
            PanelButton(stringResource(R.string.fox_mark_heading), modifier = Modifier.weight(1f), enabled = s.running) {
                msg = if (s.markAntenna()) ctx.getString(R.string.fox_heading_marked, s.heading?.roundToInt() ?: 0) else ctx.getString(R.string.fox_heading_fail)
            }
        }
        val cross = intersectBearings(lines)
        if (cross != null) KeyValue(stringResource(R.string.fox_cross), "%.5f, %.5f".format(cross.first, cross.second))

        CheckRow(stringResource(R.string.fox_beep), beep, { beep = it })
        CheckRow(stringResource(R.string.fox_buzz), buzz, { buzz = it })
        Row(horizontalArrangement = Arrangement.spacedBy(8.dp)) {
            val have = s.samples.isNotEmpty()
            PanelButton(stringResource(R.string.fox_save_csv), modifier = Modifier.weight(1f), enabled = have) { pending = toCsv(s.samples); csv.launch("onair-foxhunt.csv") }
            PanelButton(stringResource(R.string.fox_save_gpx), modifier = Modifier.weight(1f), enabled = have) { pending = toFoxGpx(s.samples, foxMarks.toList(), s.fit); gpx.launch("onair-foxhunt.gpx") }
            PanelButton(stringResource(R.string.fox_save_kml), modifier = Modifier.weight(1f), enabled = have) { pending = toKml(s.samples, s.fit); kml.launch("onair-foxhunt.kml") }
        }
        Label(stringResource(R.string.fox_privacy), size = TypeScale.CAPTION)
    }
}

/** Where the model puts the transmitter, and how sure it is. */
@Composable
private fun Estimate(s: WalkSession) {
    val fit = s.fit
    if (fit == null) { KeyValue(stringResource(R.string.fox_estimate), stringResource(R.string.fox_estimate_wait)); return }
    val away = if (s.lastLat.isNaN()) "" else "  %.0f m".format(distanceM(s.lastLat, s.lastLon, fit.lat, fit.lon))
    KeyValue(stringResource(R.string.fox_estimate), "%.5f, %.5f".format(fit.lat, fit.lon) + away)
    KeyValue(stringResource(R.string.fox_uncertainty), "%.0f x %.0f m".format(fit.ellipse.semiMajorM, fit.ellipse.semiMinorM))
    if (fit.extrapolated) Label(stringResource(R.string.fox_outside))
}

/** Points from the top of the phone to the estimate; an empty ring until there is an estimate and a compass. */
@Composable
private fun Arrow(s: WalkSession, modifier: Modifier) {
    val p = LocalPalette.current
    val fit = s.fit; val head = s.heading
    val rel = if (fit != null && head != null && !s.lastLat.isNaN()) arrowDeg(s.lastLat, s.lastLon, fit.lat, fit.lon, head) else null
    val desc = if (rel == null) stringResource(R.string.a11y_fox_arrow_none) else stringResource(R.string.a11y_fox_arrow, stringResource(R.string.a11y_fox_arrow_deg, wrap360(rel).roundToInt()))
    Canvas(modifier.semantics { contentDescription = desc }) {
        val c = Offset(size.width / 2, size.height / 2); val r = min(size.width, size.height) / 2 - 4f
        drawCircle(p.edge, r, c, style = Stroke(2f))
        if (rel != null) {
            val a = rel * PI / 180.0
            val tip = Offset(c.x + (r * sin(a)).toFloat(), c.y - (r * cos(a)).toFloat())
            drawLine(p.accent, c, tip, 6f)
            drawCircle(p.accent, 7f, tip)
        }
    }
}

/** Plays short sine beeps of a given pitch on the media stream (quiet; the user's volume applies). */
private class FoxBeeper {
    private val rate = 16000
    private val track: AudioTrack? = try {
        AudioTrack.Builder()
            .setAudioAttributes(AudioAttributes.Builder().setUsage(AudioAttributes.USAGE_MEDIA).setContentType(AudioAttributes.CONTENT_TYPE_SONIFICATION).build())
            .setAudioFormat(AudioFormat.Builder().setEncoding(AudioFormat.ENCODING_PCM_16BIT).setSampleRate(rate).setChannelMask(AudioFormat.CHANNEL_OUT_MONO).build())
            .setBufferSizeInBytes(rate / 5 * 2).setTransferMode(AudioTrack.MODE_STREAM).build().also { it.play() }
    } catch (_: Exception) { null }

    fun play(hz: Double) {
        val n = rate * 50 / 1000
        val buf = ShortArray(n) { i ->
            val env = min(1.0, min(i, n - 1 - i) / 80.0)                 // short fade in/out: no clicks
            (sin(2 * PI * hz * i / rate) * env * 9000).toInt().toShort()
        }
        track?.write(buf, 0, n)
    }

    fun release() { try { track?.stop(); track?.release() } catch (_: Exception) {} }
}
