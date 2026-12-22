// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

package io.github.adswill.onair.ui.panels

import androidx.compose.foundation.layout.Column
import androidx.compose.foundation.layout.padding
import androidx.compose.foundation.rememberScrollState
import androidx.compose.foundation.verticalScroll
import androidx.compose.runtime.Composable
import androidx.compose.runtime.getValue
import androidx.compose.ui.Modifier
import androidx.compose.ui.res.stringResource
import androidx.compose.ui.unit.dp
import androidx.lifecycle.compose.collectAsStateWithLifecycle
import io.github.adswill.onair.KeyValue
import io.github.adswill.onair.Label
import io.github.adswill.onair.R
import io.github.adswill.onair.ui.ReceiverViewModel

/** FM broadcast: everything the station sends in RDS (#436), one line each. */
object RdsPanel : ModePanel {
    override val id = "fm.rds"
    override val order = -1
    override val place = PanelPlace.LISTEN
    @Composable override fun title() = stringResource(R.string.panel_rds)
    override fun appliesTo(ctx: PanelContext) = ctx.standard == Std.FM

    @Composable
    override fun Content(vm: ReceiverViewModel, ctx: PanelContext, modifier: Modifier) {
        val t by vm.telemetry.collectAsStateWithLifecycle()
        val v = RdsView.of(t?.fm)
        Column(modifier.verticalScroll(rememberScrollState()).padding(horizontal = 12.dp, vertical = 8.dp)) {
            // no return out of the Column's content (#435: early returns from inline composable lambdas broke the slot table)
            if (v == null) Label(stringResource(R.string.results_waiting))
            else {
                KeyValue(stringResource(R.string.fm_station), v.ps)
                KeyValue(stringResource(R.string.fm_radiotext), v.radioText.ifBlank { "-" })
                KeyValue(stringResource(R.string.fm_pi), v.pi.ifBlank { "-" })
                KeyValue(stringResource(R.string.fm_programme_type), v.pty.ifBlank { "-" })
                KeyValue(stringResource(R.string.section_sound), stringResource(if (v.stereo) R.string.fm_stereo else R.string.fm_mono))
                KeyValue(stringResource(R.string.fm_rds), stringResource(if (v.synced) R.string.fm_rds_sync else R.string.fm_rds_none))
                v.rows.forEach { (k, value) -> KeyValue(k, value) }
            }
        }
    }
}
