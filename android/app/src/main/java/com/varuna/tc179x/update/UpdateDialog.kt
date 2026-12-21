package com.varuna.tc179x.update

import android.app.Activity
import android.app.AlertDialog
import android.os.Handler
import android.os.Looper
import com.varuna.tc179x.R
import java.io.File
import kotlin.concurrent.thread

/** The dialogs of an update: what is new, how the download goes, and with what to install it. */
class UpdateDialog(private val activity: Activity) {

    private val main = Handler(Looper.getMainLooper())

    private fun ui(f: () -> Unit) {
        main.post { if (!activity.isFinishing && !activity.isDestroyed) f() }
    }

    fun offer(update: Releases.Update) = ui {
        val b = AlertDialog.Builder(activity)
            .setTitle(activity.getString(R.string.update_title, update.version))
            .setMessage(Releases.plainNotes(update.body))
            .setNegativeButton(R.string.update_later, null)
            .setNeutralButton(R.string.update_page) { _, _ -> AppUpdate.openReleasePage(activity, update) }
        update.apk?.let { apk ->
            b.setPositiveButton(R.string.update_get) { _, _ -> download(apk) }
        }
        b.show()
    }

    private fun download(apk: Releases.Asset) {
        if (!AppUpdate.canInstall(activity)) {
            // The user allows it in the settings and comes back to the same offer next time.
            AppUpdate.requestInstallPermission(activity)
        }
        val d = AlertDialog.Builder(activity)
            .setTitle(R.string.update_downloading)
            .setMessage("…")
            .setCancelable(false)
            .show()
        thread(name = "update-download", isDaemon = true) {
            var shown = -1
            val file = runCatching {
                AppUpdate.download(activity, apk) { p ->
                    val percent = (p * 100).toInt()
                    if (percent != shown && percent >= 0) {
                        shown = percent
                        ui { d.setMessage("$percent %") }
                    }
                }
            }.getOrNull()
            ui {
                d.dismiss()
                if (file != null) install(file) else failed()
            }
        }
    }

    private fun failed() {
        AlertDialog.Builder(activity)
            .setMessage(R.string.update_failed)
            .setPositiveButton(android.R.string.ok, null)
            .show()
    }

    private fun install(apk: File) {
        val with = AppUpdate.installers(activity, apk)
        if (with.size < 2) {
            AppUpdate.install(activity, apk)
            return
        }
        AlertDialog.Builder(activity)
            .setTitle(R.string.update_with)
            .setItems(with.map { it.label }.toTypedArray()) { _, i ->
                AppUpdate.installWith(activity, apk, with[i])
            }
            .show()
    }
}
