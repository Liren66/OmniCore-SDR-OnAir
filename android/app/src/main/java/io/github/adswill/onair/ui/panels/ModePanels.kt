// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

package io.github.adswill.onair.ui.panels

import androidx.compose.foundation.background
import androidx.compose.foundation.gestures.detectVerticalDragGestures
import androidx.compose.foundation.horizontalScroll
import androidx.compose.foundation.layout.Box
import androidx.compose.foundation.layout.Column
import androidx.compose.foundation.layout.Row
import androidx.compose.foundation.layout.fillMaxSize
import androidx.compose.foundation.layout.fillMaxWidth
import androidx.compose.foundation.layout.heightIn
import androidx.compose.foundation.layout.padding
import androidx.compose.foundation.layout.wrapContentHeight
import androidx.compose.foundation.rememberScrollState
import androidx.compose.foundation.selection.selectable
import androidx.compose.material3.Text
import androidx.compose.runtime.Composable
import androidx.compose.runtime.Immutable
import androidx.compose.runtime.getValue
import androidx.compose.runtime.mutableStateOf
import androidx.compose.runtime.remember
import androidx.compose.runtime.rememberUpdatedState
import androidx.compose.runtime.saveable.rememberSaveable
import androidx.compose.runtime.setValue
import androidx.compose.ui.Alignment
import androidx.compose.ui.Modifier
import androidx.compose.ui.input.pointer.pointerInput
import androidx.compose.ui.res.stringResource
import androidx.compose.ui.semantics.Role
import androidx.compose.ui.semantics.contentDescription
import androidx.compose.ui.semantics.semantics
import androidx.compose.ui.text.font.FontWeight
import androidx.compose.ui.unit.dp
import androidx.compose.ui.unit.sp
import androidx.lifecycle.compose.collectAsStateWithLifecycle
import io.github.adswill.onair.LocalPalette
import io.github.adswill.onair.ModeDef
import io.github.adswill.onair.R
import io.github.adswill.onair.Sans
import io.github.adswill.onair.TypeScale
import io.github.adswill.onair.data.ReceiverState
import io.github.adswill.onair.diag.AppLog
import io.github.adswill.onair.ruleBelow
import io.github.adswill.onair.ui.ReceiverViewModel
import java.util.ServiceLoader
import java.util.concurrent.CopyOnWriteArrayList

/*
 * The extension point for mode panels (android-modes-030 and later). A mode adds a screen of its own WITHOUT touching the UI files:
 *
 *   1. Write a class that implements [ModePanel] (in your own file, e.g. ui/panels/adsb/AdsbPanel.kt).
 *   2. Register it, either way:
 *        a) a [ModePanelProvider] with a public no-argument constructor, listed in
 *           app/src/main/resources/META-INF/services/io.github.adswill.onair.ui.panels.ModePanelProvider (one class name per line;
 *           R8 keeps providers, see proguard-rules.pro), or
 *        b) ModePanels.register(MyPanel()) from code that runs at start-up (your own initialiser).
 *   3. That is all: the panel host shows every panel whose [ModePanel.appliesTo] is true for the current mode, as tabs ordered by
 *      [ModePanel.order]: on phones under the spectrum ([PanelPlace.LISTEN]) or on the Found page ([PanelPlace.FOUND]), on tablets all
 *      of them next to the spectrum. The generic panels, Signal (facts) and Tables, are there for every mode, so a mode only adds what
 *      they cannot show.
 *
 * Rules: read state through the view model's StateFlows (collectAsStateWithLifecycle), send actions through view-model or repository
 * intents, never call OnAirNative from a panel (ARCHITECTURE.md "Threading rules"); use the theme tokens (LocalPalette, MaterialTheme
 * typography, Widgets.kt) so the panel looks like OnAir; give every control a 48 dp target and a content description.
 */

/** What a panel is shown for: the current mode, as plain values (cheap to compare, so the host recomposes only on a mode change). */
@Immutable
data class PanelContext(
    val modeIndex: Int,
    val mode: ModeDef,
    /** The standard as Telemetry.standard reports it (ReceiverState.telemetryStdOf): what [Std] and the panels compare with. */
    val standard: Int,
    /** The protocol id of a shared receiver (ModeDef.subId), or null. */
    val subId: String?,
) {
    companion object {
        fun of(st: ReceiverState) = PanelContext(st.modeIndex, st.mode, ReceiverState.telemetryStdOf(st.mode.family), st.mode.subId)
    }
}

/** Where a panel belongs: next to the spectrum (what is on the air now), or on the Found page (lists, tables, maps). */
enum class PanelPlace { LISTEN, FOUND }

/** One panel: a tab in the panel host. */
interface ModePanel {
    /** Unique and stable (it is saved as the selected tab), e.g. "results" or "adsb.map". */
    val id: String
    /** Lower comes first; the built-in Signal panel is 0. */
    val order: Int get() = 100
    val place: PanelPlace get() = PanelPlace.FOUND
    @Composable fun title(): String
    fun appliesTo(ctx: PanelContext): Boolean
    @Composable fun Content(vm: ReceiverViewModel, ctx: PanelContext, modifier: Modifier)
}

/** Lists panels; found with java.util.ServiceLoader. */
interface ModePanelProvider {
    fun panels(): List<ModePanel>
}

object ModePanels {
    private val registered = CopyOnWriteArrayList<ModePanel>()

    private val fromProviders: List<ModePanel> by lazy {
        try {
            ServiceLoader.load(ModePanelProvider::class.java, ModePanelProvider::class.java.classLoader).flatMap { it.panels() }
        } catch (e: Throwable) { AppLog.e("app", "mode panel providers failed to load", e); emptyList() }
    }

    /** Adds a panel at run time (idempotent by id). */
    fun register(panel: ModePanel) {
        if (registered.none { it.id == panel.id }) registered.add(panel)
    }

    fun all(): List<ModePanel> = (listOf(SignalPanel) + fromProviders + registered).distinctBy { it.id }.sortedBy { it.order }

    fun forMode(ctx: PanelContext): List<ModePanel> = all().filter { p ->
        try { p.appliesTo(ctx) } catch (e: Throwable) { AppLog.e("app", "panel ${p.id} failed", e); false }
    }
}

/**
 * Shows the panels of the current mode under one bar: their names, the shown one lit. [place] limits them to one page (phones); null
 * shows all (two panes). [onDragBar] makes the bar the handle that resizes the panel.
 */
@Composable
fun PanelHost(vm: ReceiverViewModel, modifier: Modifier = Modifier, place: PanelPlace? = null, onDragBar: ((Float) -> Unit)? = null, onDragEnd: () -> Unit = {}) {
    val p = LocalPalette.current
    val st by vm.state.collectAsStateWithLifecycle()
    val ctx = remember(st.modeIndex, st.mode) { PanelContext.of(st) }
    val panels = remember(ctx, place) { ModePanels.forMode(ctx).filter { place == null || it.place == place } }
    var selectedId by rememberSaveable(ctx.modeIndex, place) { mutableStateOf(panels.firstOrNull()?.id ?: "") }
    val sel = panels.firstOrNull { it.id == selectedId } ?: panels.firstOrNull()
    val drag by rememberUpdatedState(onDragBar)
    val dragEnd by rememberUpdatedState(onDragEnd)
    val handle = stringResource(R.string.cd_split_handle)
    Column(modifier.background(p.window)) {
        Row(
            Modifier.fillMaxWidth().background(p.header).ruleBelow(p.border)
                .then(if (onDragBar == null) Modifier else Modifier.semantics { contentDescription = handle }
                    .pointerInput(Unit) { detectVerticalDragGestures(onDragEnd = { dragEnd() }) { _, dy -> drag?.invoke(dy) } })
                .horizontalScroll(rememberScrollState()),
            verticalAlignment = Alignment.CenterVertically,
        ) {
            for (panel in panels) {
                val on = panel == sel
                Text(
                    panel.title(),
                    Modifier.then(if (panels.size > 1) Modifier.background(if (on) p.selected else p.header).selectable(on, role = Role.Tab) { selectedId = panel.id } else Modifier)
                        .heightIn(min = if (place == PanelPlace.LISTEN) 36.dp else 44.dp).wrapContentHeight().padding(horizontal = 12.dp),
                    color = if (on) p.text else p.muted, fontFamily = Sans, fontSize = TypeScale.SMALL.sp, fontWeight = FontWeight.SemiBold, maxLines = 1,
                )
            }
        }
        Box(Modifier.fillMaxSize()) { sel?.Content(vm, ctx, Modifier.fillMaxSize()) }
    }
}
