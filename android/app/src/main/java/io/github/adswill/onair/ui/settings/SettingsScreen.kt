// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

package io.github.adswill.onair.ui.settings

import androidx.compose.foundation.background
import androidx.compose.foundation.layout.Column
import androidx.compose.foundation.layout.Spacer
import androidx.compose.foundation.layout.fillMaxSize
import androidx.compose.foundation.layout.height
import androidx.compose.foundation.layout.padding
import androidx.compose.foundation.rememberScrollState
import androidx.compose.foundation.verticalScroll
import androidx.compose.runtime.Composable
import androidx.compose.runtime.getValue
import androidx.compose.runtime.remember
import androidx.compose.ui.Modifier
import androidx.compose.ui.platform.LocalContext
import androidx.compose.ui.res.stringResource
import androidx.compose.ui.unit.dp
import androidx.lifecycle.compose.collectAsStateWithLifecycle
import io.github.adswill.onair.CheckRow
import io.github.adswill.onair.Dropdown
import io.github.adswill.onair.HeaderBar
import io.github.adswill.onair.Label
import io.github.adswill.onair.LinkRow
import io.github.adswill.onair.LocalPalette
import io.github.adswill.onair.R
import io.github.adswill.onair.Section
import io.github.adswill.onair.TypeScale
import io.github.adswill.onair.settings.Settings
import io.github.adswill.onair.ui.ReceiverViewModel
import io.github.adswill.onair.ui.UiPrefs

/**
 * Settings of the app itself, opened from the Radio page. Whatever belongs to a screen is on that screen: the radio and the display on
 * Radio, the step in the frequency dialog, sound and recording behind the button beside the volume, the mode filters on Modes.
 */
@Composable
fun SettingsScreen(vm: ReceiverViewModel, onOpenLog: () -> Unit, onOpenAbout: () -> Unit, onOpenCodecs: () -> Unit, onRunSetup: () -> Unit, modifier: Modifier = Modifier) {
    val s by vm.viewSettings.collectAsStateWithLifecycle()
    val ui by vm.ui.collectAsStateWithLifecycle()
    val actions = remember(vm) { vmSettingsActions(vm) }
    SettingsContent(s, ui, actions, onOpenLog, onOpenAbout, onOpenCodecs, onRunSetup, modifier)
}

/** What the settings screen changes; the view model in the app, a no-op in previews. */
interface SettingsActions {
    fun setAutoStart(on: Boolean)
    fun setMapConsent(v: Int)
    fun setReduceMotion(on: Boolean)
    fun setSpeakDecodes(on: Boolean)
    fun setHighContrast(on: Boolean)
}

private fun vmSettingsActions(vm: ReceiverViewModel) = object : SettingsActions {
    override fun setAutoStart(on: Boolean) = vm.setAutoStart(on)
    override fun setMapConsent(v: Int) = vm.setMapConsent(v)
    override fun setReduceMotion(on: Boolean) = vm.setReduceMotion(on)
    override fun setSpeakDecodes(on: Boolean) = vm.setSpeakDecodes(on)
    override fun setHighContrast(on: Boolean) = vm.setHighContrast(on)
}

@Composable
fun SettingsContent(
    s: Settings, ui: UiPrefs, vm: SettingsActions, onOpenLog: () -> Unit, onOpenAbout: () -> Unit, onOpenCodecs: () -> Unit, onRunSetup: () -> Unit,
    modifier: Modifier = Modifier,
) {
    val ctx = LocalContext.current
    Column(modifier.fillMaxSize().background(LocalPalette.current.window).verticalScroll(rememberScrollState())) {
        HeaderBar(stringResource(R.string.settings_receiving))
        Section {
            CheckRow(stringResource(R.string.auto_start), ui.autoStart, vm::setAutoStart)
            val exempt = remember { Battery.exempt(ctx) }
            LinkRow(stringResource(if (exempt) R.string.battery_ok else R.string.battery_title)) { Battery.request(ctx) }
            val consent = listOf(stringResource(R.string.map_ask), stringResource(R.string.map_yes), stringResource(R.string.map_no))
            Dropdown(consent, s.mapConsent.coerceIn(0, 2), { vm.setMapConsent(it) }, label = stringResource(R.string.map_tiles))
            LinkRow(stringResource(R.string.codecs_title), onClick = onOpenCodecs)
        }
        HeaderBar(stringResource(R.string.watch_title))
        Section { WatchSettings(s) }
        HeaderBar(stringResource(R.string.settings_access))
        Section {
            CheckRow(stringResource(R.string.high_contrast), ui.highContrast, vm::setHighContrast, help = stringResource(R.string.high_contrast_help))
            CheckRow(stringResource(R.string.reduce_motion), ui.reduceMotion, vm::setReduceMotion, help = stringResource(R.string.reduce_motion_help))
            CheckRow(stringResource(R.string.speak_decodes), ui.speakDecodes, vm::setSpeakDecodes, help = stringResource(R.string.speak_decodes_help))
            Label(stringResource(R.string.font_scale_note), Modifier.padding(vertical = 8.dp), size = TypeScale.CAPTION)
        }
        HeaderBar(stringResource(R.string.update_title))
        Section { UpdateSettings(s) }
        HeaderBar(stringResource(R.string.settings_help))
        Section {
            LinkRow(stringResource(R.string.run_setup), onClick = onRunSetup)
            LinkRow(stringResource(R.string.log_title), onClick = onOpenLog)
            LinkRow(stringResource(R.string.about_title), onClick = onOpenAbout)
        }
        Spacer(Modifier.height(24.dp))
    }
}
