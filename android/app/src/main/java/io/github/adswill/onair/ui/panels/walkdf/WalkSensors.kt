// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

package io.github.adswill.onair.ui.panels.walkdf

import android.annotation.SuppressLint
import android.content.Context
import android.hardware.GeomagneticField
import android.hardware.Sensor
import android.hardware.SensorEvent
import android.hardware.SensorEventListener
import android.hardware.SensorManager
import android.location.Location
import android.location.LocationListener
import android.location.LocationManager
import android.net.Uri
import android.os.Looper
import androidx.compose.runtime.getValue
import androidx.compose.runtime.setValue
import io.github.adswill.onair.R
import io.github.adswill.onair.diag.AppLog
import io.github.adswill.onair.ui.AppPermission
import io.github.adswill.onair.ui.Permissions

/** Writes an export to the file the user chose. */
internal fun writeTo(ctx: Context, uri: Uri?, text: String, report: (String) -> Unit) {
    if (uri == null) return
    try {
        ctx.contentResolver.openOutputStream(uri)?.use { it.write(text.toByteArray(Charsets.UTF_8)) }
        report(ctx.getString(R.string.fox_saved))
    } catch (e: Exception) { AppLog.w("foxhunt", "export failed: ${e.message}"); report(ctx.getString(R.string.fox_save_failed)) }
}

/** GPS (1 s) and compass (rotation vector) listeners; returns the function that stops them. */
@SuppressLint("MissingPermission")
internal fun startSensors(ctx: Context, report: (String) -> Unit): () -> Unit {
    val s = WalkSession
    val lm = ctx.getSystemService(Context.LOCATION_SERVICE) as LocationManager
    val sm = ctx.getSystemService(Context.SENSOR_SERVICE) as SensorManager
    var declination = 0f
    val ll = LocationListener { l: Location ->
        s.lastLat = l.latitude; s.lastLon = l.longitude
        s.lastAcc = if (l.hasAccuracy()) l.accuracy.toDouble() else 30.0
        s.lastFixMs = System.currentTimeMillis()
        declination = GeomagneticField(l.latitude.toFloat(), l.longitude.toFloat(), 0f, s.lastFixMs).declination
    }
    try {
        if (!Permissions.granted(ctx, AppPermission.LOCATION)) throw SecurityException("no location permission")
        lm.requestLocationUpdates(LocationManager.GPS_PROVIDER, 1000L, 0f, ll, Looper.getMainLooper())
    } catch (e: Exception) { report(ctx.getString(R.string.fox_no_gps, e.message ?: "")); AppLog.w("foxhunt", "GPS: ${e.message}") }
    val rot = FloatArray(9); val ori = FloatArray(3)
    val sl = object : SensorEventListener {
        override fun onSensorChanged(e: SensorEvent) {
            SensorManager.getRotationMatrixFromVector(rot, e.values)
            SensorManager.getOrientation(rot, ori)
            s.heading = wrap360(Math.toDegrees(ori[0].toDouble()) + declination)       // portrait, phone top = heading
        }
        override fun onAccuracyChanged(sensor: Sensor?, accuracy: Int) {}
    }
    val sensor = sm.getDefaultSensor(Sensor.TYPE_ROTATION_VECTOR)
    if (sensor != null) sm.registerListener(sl, sensor, SensorManager.SENSOR_DELAY_UI) else report(ctx.getString(R.string.fox_no_compass))
    return { try { lm.removeUpdates(ll) } catch (_: Exception) {}; sm.unregisterListener(sl) }
}
