// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

package io.github.adswill.onair.ui.receiver

import androidx.compose.foundation.background
import androidx.compose.foundation.border
import androidx.compose.foundation.clickable
import androidx.compose.foundation.gestures.detectHorizontalDragGestures
import androidx.compose.foundation.layout.Arrangement
import androidx.compose.foundation.layout.Box
import androidx.compose.foundation.layout.BoxWithConstraints
import androidx.compose.foundation.layout.Column
import androidx.compose.foundation.layout.Row
import androidx.compose.foundation.layout.fillMaxHeight
import androidx.compose.foundation.layout.fillMaxSize
import androidx.compose.foundation.layout.fillMaxWidth
import androidx.compose.foundation.layout.heightIn
import androidx.compose.foundation.layout.padding
import androidx.compose.foundation.layout.size
import androidx.compose.foundation.layout.width
import androidx.compose.foundation.rememberScrollState
import androidx.compose.foundation.verticalScroll
import androidx.compose.material3.AlertDialog
import androidx.compose.material3.Icon
import androidx.compose.material3.Text
import androidx.compose.material3.TextButton
import androidx.compose.runtime.Composable
import androidx.compose.runtime.derivedStateOf
import androidx.compose.runtime.getValue
import androidx.compose.runtime.mutableFloatStateOf
import androidx.compose.runtime.mutableStateOf
import androidx.compose.runtime.remember
import androidx.compose.runtime.rememberCoroutineScope
import androidx.compose.runtime.setValue
import androidx.compose.ui.Alignment
import androidx.compose.ui.Modifier
import androidx.compose.ui.draw.clip
import androidx.compose.ui.input.pointer.pointerInput
import androidx.compose.ui.platform.LocalContext
import androidx.compose.ui.res.stringArrayResource
import androidx.compose.ui.res.stringResource
import androidx.compose.ui.semantics.Role
import androidx.compose.ui.semantics.contentDescription
import androidx.compose.ui.semantics.semantics
import androidx.compose.ui.text.font.FontWeight
import androidx.compose.ui.text.style.TextOverflow
import androidx.compose.ui.unit.dp
import androidx.compose.ui.unit.sp
import androidx.lifecycle.compose.collectAsStateWithLifecycle
import io.github.adswill.onair.CheckRow
import io.github.adswill.onair.ControlShape
import io.github.adswill.onair.Dropdown
import io.github.adswill.onair.FlatSlider
import io.github.adswill.onair.Label
import io.github.adswill.onair.LocalPalette
import io.github.adswill.onair.LocalSpacing
import io.github.adswill.onair.Mono
import io.github.adswill.onair.OnAirIconButton
import io.github.adswill.onair.OnAirIcons
import io.github.adswill.onair.PanelButton
import io.github.adswill.onair.R
import io.github.adswill.onair.Sans
import io.github.adswill.onair.SectionLabel
import io.github.adswill.onair.SliderRow
import io.github.adswill.onair.ToolRow
import io.github.adswill.onair.TypeScale
import io.github.adswill.onair.data.IqFiles
import io.github.adswill.onair.data.IqRecording
import io.github.adswill.onair.data.Phase
import io.github.adswill.onair.data.ReceiverState
import io.github.adswill.onair.model.LockState
import io.github.adswill.onair.model.Telemetry
import io.github.adswill.onair.ruleBelow
import io.github.adswill.onair.ui.LocalAppLayout
import io.github.adswill.onair.ui.ReceiverViewModel
import io.github.adswill.onair.ui.panels.PanelHost
import io.github.adswill.onair.ui.panels.PanelPlace
import io.github.adswill.onair.ui.politeLiveRegion
import java.util.Locale
import kotlinx.coroutines.Dispatchers
import kotlinx.coroutines.launch
import kotlinx.coroutines.withContext

/**
 * The Listen page. Phone portrait: frequency and mode, spectrum and waterfall, what the signal says, then one row with start, volume,
 * sound settings and record. Landscape and tablets: the same on the left, every panel of the mode on the right.
 */
@Composable
fun ReceiverScreen(vm: ReceiverViewModel, onModeClick: () -> Unit, onToggle: () -> Unit, modifier: Modifier = Modifier) {
    val layout = LocalAppLayout.current
    val p = LocalPalette.current
    val ui by vm.ui.collectAsStateWithLifecycle()
    if (layout.twoPane) BoxWithConstraints(modifier.fillMaxSize().background(p.window)) {
        val totalW = constraints.maxWidth.toFloat().coerceAtLeast(1f)
        var split by remember(ui.landscapeSplit) { mutableFloatStateOf(clampSplit(ui.landscapeSplit)) }
        Row(Modifier.fillMaxSize()) {
            Column(Modifier.weight(split).fillMaxHeight()) {
                ReceiverHeader(vm, compact = layout.shortHeight, onModeClick = onModeClick)
                SpectrumWaterfall(vm, ui.centreTuning, Modifier.weight(1f).fillMaxWidth())
                ControlBar(vm, onToggle)
            }
            val splitDesc = stringResource(R.string.cd_split_handle)
            // a draggable divider: the user gives the spectrum more or less of the width (#810)
            Box(
                Modifier.width(16.dp).fillMaxHeight().background(p.panel).semantics { contentDescription = splitDesc }
                    .pointerInput(totalW) {
                        detectHorizontalDragGestures(onDragEnd = { vm.setLandscapeSplit(split) }) { _, dx -> split = clampSplit(split + dx / totalW) }
                    },
                contentAlignment = Alignment.Center,
            ) { Box(Modifier.width(1.dp).fillMaxHeight().background(p.border)) }
            PanelHost(vm, Modifier.weight(1f - split).fillMaxHeight())
        }
    } else Column(modifier.fillMaxSize().background(p.window)) {
        ReceiverHeader(vm, compact = false, onModeClick = onModeClick)
        BoxWithConstraints(Modifier.weight(1f).fillMaxWidth()) {
            val total = constraints.maxHeight.toFloat().coerceAtLeast(1f)
            val stored by vm.viewSettings.collectAsStateWithLifecycle()
            var fraction by remember(stored.sheetFraction) { mutableFloatStateOf(stored.sheetFraction.coerceIn(0.15f, 0.75f)) }
            Column(Modifier.fillMaxSize()) {
                SpectrumWaterfall(vm, ui.centreTuning, Modifier.weight(1f - fraction).fillMaxWidth())
                // the panel's bar is the handle: drag it to give the spectrum or the data more room
                PanelHost(
                    vm, Modifier.weight(fraction).fillMaxWidth(), PanelPlace.LISTEN,
                    onDragBar = { dy -> fraction = (fraction - dy / total).coerceIn(0.15f, 0.75f) }, onDragEnd = { vm.setSheetFraction(fraction) },
                )
            }
        }
        ControlBar(vm, onToggle)
    }
}

/** Frequency, mode and the state of the signal. */
@Composable
fun ReceiverHeader(vm: ReceiverViewModel, compact: Boolean, onModeClick: () -> Unit) {
    val st by vm.state.collectAsStateWithLifecycle()
    val t by vm.telemetry.collectAsStateWithLifecycle()
    val ui by vm.ui.collectAsStateWithLifecycle()
    val names = stringArrayResource(R.array.mode_names)
    // only the lock state and SNR of the telemetry matter here: a derived value, so a new report with the same lock does not recompose
    val lock by remember { derivedStateOf { t?.lock } }
    val snr by remember { derivedStateOf { t?.snrDb?.let { Math.round(it * 10) / 10.0 } } }
    val meters = vm.meters.collectAsStateWithLifecycle()
    val overload by remember { derivedStateOf { meters.value.clip > 0.001f } }
    HeaderContent(
        st = st, modeName = names.getOrElse(st.modeIndex) { "" }, lock = lock, snrDb = snr, overload = overload, stepHz = ui.stepHz,
        compact = compact, onTune = vm::tune, onStepHz = vm::setStepHz, onModeClick = onModeClick, stepsAligned = ui.tapSteps, onStepsAligned = vm::setTapSteps,
    )
}

@Composable
fun HeaderContent(
    st: ReceiverState, modeName: String, lock: LockState?, snrDb: Double?, overload: Boolean, stepHz: Double, compact: Boolean,
    onTune: (Double) -> Unit, onStepHz: (Double) -> Unit, onModeClick: () -> Unit, stepsAligned: Boolean = false, onStepsAligned: (Boolean) -> Unit = {},
) {
    val p = LocalPalette.current
    val state = stringResource(
        when {
            st.phase == Phase.STARTING -> R.string.state_starting
            st.phase == Phase.STOPPING -> R.string.state_stopping
            !st.running -> R.string.state_off
            lock == LockState.LOCKED -> R.string.state_locked
            lock == LockState.CONVERGING -> R.string.state_converging
            else -> R.string.state_searching
        },
    ).lowercase()
    Column(Modifier.fillMaxWidth().background(p.panel).ruleBelow(p.border).padding(start = 12.dp, end = 4.dp, top = if (compact) 0.dp else 4.dp, bottom = if (compact) 4.dp else 8.dp)) {
        FrequencyDisplay(st.freqMhz, stepHz, autoStepHz(st.channelHz()), onTune, onStepHz, Modifier.fillMaxWidth(), maxSize = if (compact) 26 else TypeScale.HERO, aligned = stepsAligned, onAligned = onStepsAligned)
        Row(Modifier.fillMaxWidth().padding(end = 8.dp), verticalAlignment = Alignment.CenterVertically, horizontalArrangement = Arrangement.spacedBy(12.dp)) {
            Row(
                Modifier.weight(1f, fill = false).width(200.dp).heightIn(min = LocalSpacing.current.touch).clip(ControlShape).background(p.button).border(1.dp, p.edge, ControlShape)
                    .clickable(role = Role.Button, onClick = onModeClick).padding(horizontal = 12.dp),
                verticalAlignment = Alignment.CenterVertically,
            ) {
                Text(modeName, Modifier.weight(1f), color = p.text, fontFamily = Sans, fontSize = TypeScale.BODY.sp, fontWeight = FontWeight.Medium, maxLines = 1, overflow = TextOverflow.Ellipsis)
                Icon(OnAirIcons.ChevronDown, contentDescription = null, tint = p.muted, modifier = Modifier.size(16.dp))
            }
            Column(Modifier.weight(1f).semantics(mergeDescendants = true) {}.politeLiveRegion(), horizontalAlignment = Alignment.End) {
                val snr = if (st.running && snrDb != null) stringResource(R.string.snr_db, String.format(Locale.US, "%.1f", snrDb)) + "  " else ""
                Text(snr + state, color = if (st.running) p.text else p.muted, fontFamily = Mono, fontSize = TypeScale.CAPTION.sp, maxLines = 2)
                if (st.running && overload) Text(stringResource(R.string.clipping), color = p.warn, fontFamily = Mono, fontSize = TypeScale.CAPTION.sp, maxLines = 1)
            }
        }
    }
}

/** Start / stop, volume, sound settings, record: one row at the bottom, the only place these controls exist. */
@Composable
fun ControlBar(vm: ReceiverViewModel, onToggle: () -> Unit) {
    val s by vm.viewSettings.collectAsStateWithLifecycle()
    val st by vm.state.collectAsStateWithLifecycle()
    val rec by vm.rec.collectAsStateWithLifecycle()
    var settings by remember { mutableStateOf(false) }
    val status = when {
        rec.active -> stringResource(R.string.iq_recording_status, IqRecording.clock(rec.seconds), IqRecording.size(rec.bytes), IqRecording.size(rec.capBytes)) +
            if (rec.nearCap) "\n" + stringResource(R.string.iq_near_cap) else ""
        else -> rec.error
    }
    ControlBarContent(
        active = st.active, running = st.running, volume = s.volume, muted = s.muted, recording = rec.active, status = status, onToggle = onToggle,
        onVolume = { vm.setSound(it, false) }, onSettings = { settings = true }, onRecord = { if (rec.active) vm.stopRecording() else vm.startRecording() },
    )
    if (settings) SoundDialog(vm) { settings = false }
}

@Composable
fun ControlBarContent(
    active: Boolean, running: Boolean, volume: Float, muted: Boolean, recording: Boolean, status: String,
    onToggle: () -> Unit, onVolume: (Float) -> Unit, onSettings: () -> Unit, onRecord: () -> Unit,
) {
    val p = LocalPalette.current
    var vol by remember(volume) { mutableFloatStateOf(volume) }
    Column(Modifier.fillMaxWidth().background(p.panel)) {
        Box(Modifier.fillMaxWidth().heightIn(min = 1.dp, max = 1.dp).background(p.border))
        if (status.isNotEmpty()) Text(
            status, Modifier.fillMaxWidth().padding(start = 12.dp, end = 12.dp, top = 6.dp).politeLiveRegion(), color = p.text, fontFamily = Mono, fontSize = TypeScale.CAPTION.sp,
        )
        Row(Modifier.fillMaxWidth().padding(horizontal = 12.dp, vertical = 8.dp), horizontalArrangement = Arrangement.spacedBy(8.dp), verticalAlignment = Alignment.CenterVertically) {
            PanelButton(stringResource(if (active) R.string.stop else R.string.run), modifier = Modifier.width(84.dp), onClick = onToggle)
            FlatSlider(
                vol, { vol = it }, stringResource(R.string.volume), if (muted) stringResource(R.string.mute) else "${(vol * 100).toInt()} %",
                Modifier.weight(1f), onDone = { onVolume(vol) },
            )
            OnAirIconButton(if (muted) OnAirIcons.SpeakerOff else OnAirIcons.Sliders, stringResource(R.string.sound_settings), onClick = onSettings)
            Box(
                Modifier.size(LocalSpacing.current.touch).clip(ControlShape).background(if (recording) p.recording else p.button).border(1.dp, p.edge, ControlShape)
                    .clickable(enabled = running || recording, role = Role.Button, onClick = onRecord),
                contentAlignment = Alignment.Center,
            ) {
                val what = stringResource(if (recording) R.string.iq_stop else R.string.iq_record)
                Icon(if (recording) OnAirIcons.Stop else OnAirIcons.Record, contentDescription = what, tint = if (running || recording) p.bad else p.zero, modifier = Modifier.size(22.dp))
            }
        }
    }
}

/** Mute, squelch and what the record button does with its files. Recordings stay on the phone until the user shares them. */
@Composable
private fun SoundDialog(vm: ReceiverViewModel, onDismiss: () -> Unit) {
    val ctx = LocalContext.current
    val s by vm.viewSettings.collectAsStateWithLifecycle()
    val st by vm.state.collectAsStateWithLifecycle()
    var capMb by remember { mutableStateOf(vm.recordingCapMb()) }
    var autoSave by remember { mutableStateOf(vm.recordingAutoSave()) }
    var note by remember { mutableStateOf("") }
    var saving by remember { mutableStateOf(false) }
    val scope = rememberCoroutineScope()
    val last = remember { vm.lastRecording() }
    AlertDialog(
        onDismissRequest = onDismiss,
        title = { Text(stringResource(R.string.sound_settings)) },
        text = {
            Column(Modifier.verticalScroll(rememberScrollState())) {
                CheckRow(stringResource(R.string.mute), s.muted, { vm.setSound(s.volume, it) })
                if (ReceiverState.telemetryStdOf(st.mode.family) == Telemetry.STD_GENERAL) {
                    CheckRow(stringResource(R.string.general_squelch), s.genSquelch, { vm.setGeneral(s.genDemod, it, s.genSquelchAuto, s.genSquelchDb) })
                    if (s.genSquelch) {
                        CheckRow(stringResource(R.string.general_squelch_auto), s.genSquelchAuto, { vm.setGeneral(s.genDemod, true, it, s.genSquelchDb) })
                        var level by remember(s.genSquelchDb) { mutableFloatStateOf(s.genSquelchDb) }
                        if (!s.genSquelchAuto) SliderRow(stringResource(R.string.general_squelch_level), level, -120f..0f, "${level.toInt()} dB", { level = it }, { vm.setGeneral(s.genDemod, true, false, level) })
                    }
                }
                SectionLabel(stringResource(R.string.iq_record))
                val caps = IqRecording.capChoicesMb.toList()
                Dropdown(caps.map { IqRecording.size(it * 1048576L) }, caps.indexOf(capMb).coerceAtLeast(0), { capMb = caps[it]; vm.setRecordingCapMb(capMb) }, label = stringResource(R.string.iq_cap_title))
                CheckRow(stringResource(R.string.iq_autosave), autoSave, { autoSave = it; vm.setRecordingAutoSave(it) })
                if (last != null) ToolRow {
                    PanelButton(stringResource(R.string.iq_share), modifier = Modifier.weight(1f)) { ctx.startActivity(IqFiles.shareIntent(ctx, last)) }
                    PanelButton(stringResource(R.string.iq_save_downloads), modifier = Modifier.weight(1f)) {
                        if (!saving) scope.launch {   // a recording can be gigabytes: never on the screen's thread
                            saving = true; note = ctx.getString(R.string.iq_saving)
                            val ok = withContext(Dispatchers.IO) { IqFiles.saveToDownloads(ctx, last) }
                            saving = false; note = ctx.getString(if (ok) R.string.iq_saved else R.string.iq_save_failed)
                        }
                    }
                }
                if (note.isNotEmpty()) Label(note, Modifier.politeLiveRegion())
                Label(stringResource(R.string.iq_privacy), Modifier.padding(top = 6.dp), size = TypeScale.CAPTION)
            }
        },
        confirmButton = { TextButton(onDismiss) { Text(stringResource(R.string.close)) } },
    )
}
