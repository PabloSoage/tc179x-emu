package com.varuna.tc179x

import android.app.NativeActivity
import android.content.ActivityNotFoundException
import android.content.Intent
import android.net.Uri
import android.os.Build
import android.os.Bundle
import android.provider.OpenableColumns
import android.view.WindowInsets
import android.widget.Toast
import com.varuna.tc179x.update.AppUpdate
import com.varuna.tc179x.update.UpdateDialog
import java.io.File
import java.io.IOException
import kotlin.concurrent.thread

/**
 * The window is the native code's (crates/android). What it cannot do is here: the
 * system's file picker, and what the system bars and the keyboard cover.
 */
class MainActivity : NativeActivity() {

    /** The file on its way out while the user says where to keep it. */
    private var leaving: String? = null

    override fun onCreate(state: Bundle?) {
        super.onCreate(state)
        leaving = state?.getString(LEAVING)
        window.decorView.setOnApplyWindowInsetsListener { _, i ->
            giveInsets(i)
            i
        }
        if (Build.VERSION.SDK_INT >= 30) window.setDecorFitsSystemWindows(false)
        AppUpdate.checkOnStart(this) { UpdateDialog(this).offer(it) }
    }

    override fun onSaveInstanceState(state: Bundle) {
        super.onSaveInstanceState(state)
        state.putString(LEAVING, leaving)
    }

    private fun giveInsets(i: WindowInsets) {
        if (Build.VERSION.SDK_INT >= 30) {
            val x = i.getInsets(
                WindowInsets.Type.systemBars() or WindowInsets.Type.displayCutout() or
                    WindowInsets.Type.ime()
            )
            insets(x.left, x.top, x.right, x.bottom)
        } else {
            @Suppress("DEPRECATION")
            insets(
                i.systemWindowInsetLeft, i.systemWindowInsetTop,
                i.systemWindowInsetRight, i.systemWindowInsetBottom
            )
        }
    }

    /** Asks for a file to read; called from the native code's thread. */
    @Suppress("unused")
    fun pick(purpose: Int) = runOnUiThread {
        ask(
            Intent(Intent.ACTION_OPEN_DOCUMENT)
                .addCategory(Intent.CATEGORY_OPENABLE)
                .setType("*/*"),
            purpose,
        )
    }

    /** Asks where to keep the file at [path]; called from the native code's threads. */
    @Suppress("unused")
    fun export(path: String) = runOnUiThread {
        leaving = path
        ask(
            Intent(Intent.ACTION_CREATE_DOCUMENT)
                .addCategory(Intent.CATEGORY_OPENABLE)
                .setType("application/octet-stream")
                .putExtra(Intent.EXTRA_TITLE, File(path).name),
            EXPORT,
        )
    }

    private fun ask(intent: Intent, request: Int) {
        try {
            @Suppress("DEPRECATION")
            startActivityForResult(intent, request)
        } catch (_: ActivityNotFoundException) {
            say(R.string.no_picker)
        }
    }

    @Deprecated("The framework's own; NativeActivity has no other")
    override fun onActivityResult(request: Int, result: Int, data: Intent?) {
        val uri = data?.data?.takeIf { result == RESULT_OK }
        if (request == EXPORT) {
            val from = leaving?.let(::File)
            leaving = null
            if (from != null) thread { copyOut(from, uri) }
        } else if (uri != null) {
            thread { copyIn(request, uri) }
        }
    }

    /**
     * Copies the chosen document into the app's storage, in a folder of its purpose that
     * holds only the last one, and gives its path to the native code. Read-only: one of
     * them may be a library to load.
     */
    private fun copyIn(purpose: Int, uri: Uri) {
        val dir = File(filesDir, "images/$purpose")
        val part = File(dir, ".part")
        try {
            dir.mkdirs()
            val input = contentResolver.openInputStream(uri) ?: throw IOException("no stream")
            input.use { from -> part.outputStream().use { from.copyTo(it) } }
            val out = File(dir, nameOf(uri))
            dir.listFiles()?.filter { it != part }?.forEach { it.delete() }
            part.setReadOnly()
            if (!part.renameTo(out)) throw IOException("rename")
            picked(purpose, out.path)
        } catch (_: IOException) {
            part.delete()
            say(R.string.not_read)
        } catch (_: SecurityException) {
            part.delete()
            say(R.string.not_read)
        }
    }

    private fun copyOut(from: File, uri: Uri?) {
        try {
            if (uri != null) {
                val out = contentResolver.openOutputStream(uri, "wt") ?: throw IOException("no stream")
                out.use { to -> from.inputStream().use { it.copyTo(to) } }
                say(R.string.saved)
            }
        } catch (_: IOException) {
            say(R.string.not_saved)
        } catch (_: SecurityException) {
            say(R.string.not_saved)
        } finally {
            from.delete()
        }
    }

    private fun nameOf(uri: Uri): String {
        val name = contentResolver.query(uri, arrayOf(OpenableColumns.DISPLAY_NAME), null, null, null)
            ?.use { if (it.moveToFirst()) it.getString(0) else null }
        // The bench options are split at spaces, and a name must not leave its folder.
        return name?.replace(Regex("[^A-Za-z0-9._-]"), "_")?.trimStart('.')
            ?.takeIf { it.isNotEmpty() } ?: "file"
    }

    private fun say(text: Int) = runOnUiThread {
        Toast.makeText(this, text, Toast.LENGTH_LONG).show()
    }

    companion object {
        private const val EXPORT = 1000
        private const val LEAVING = "leaving"

        init {
            System.loadLibrary("tc179x_android")
        }

        @JvmStatic
        external fun picked(purpose: Int, path: String)

        @JvmStatic
        external fun insets(left: Int, top: Int, right: Int, bottom: Int)
    }
}
