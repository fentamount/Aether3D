package com.aether3d

import android.app.Activity
import android.content.res.AssetManager
import android.graphics.Color
import android.os.Bundle
import android.view.Choreographer
import android.view.Gravity
import android.view.MotionEvent
import android.view.Surface
import android.view.SurfaceHolder
import android.view.SurfaceView
import android.view.View
import android.widget.Button
import android.widget.FrameLayout
import android.widget.HorizontalScrollView
import android.widget.LinearLayout
import android.widget.TextView

/** SurfaceView + Choreographer front end for the native EditorAppController. */
class MainActivity : Activity(), SurfaceHolder.Callback, Choreographer.FrameCallback {
    private lateinit var root: FrameLayout
    private lateinit var surfaceView: SurfaceView
    private val hudViews = mutableListOf<View>()
    private var surfaceReady = false
    private var renderLoopRunning = false
    private var nextHudId = 1

    private val frameScheduler = Choreographer.getInstance()

    override fun onCreate(savedInstanceState: Bundle?) {
        super.onCreate(savedInstanceState)
        nativeInit()

        root = FrameLayout(this)
        surfaceView = SurfaceView(this).apply {
            holder.addCallback(this@MainActivity)
            setOnTouchListener { _, event ->
                forwardTouch(event)
                true
            }
        }
        root.addView(surfaceView, FrameLayout.LayoutParams(
            FrameLayout.LayoutParams.MATCH_PARENT,
            FrameLayout.LayoutParams.MATCH_PARENT
        ))

        val topRow = createToolbarRow(
            listOf(
                "Object" to 6,
                "Edit" to 7,
                "Select" to 8,
                "Move" to 9,
                "Rotate" to 10,
                "Scale" to 11,
                "Space" to 12
            )
        )
        root.addView(topRow, FrameLayout.LayoutParams(
            FrameLayout.LayoutParams.MATCH_PARENT,
            FrameLayout.LayoutParams.WRAP_CONTENT,
            Gravity.TOP
        ).apply { topMargin = dp(12) })

        val bottomRow = createToolbarRow(
            listOf(
                "Cube" to 0,
                "Cylinder" to 1,
                "Bevel" to 16,
                "Boolean" to 19,
                "Extrude" to 21,
                "Undo" to 25,
                "Redo" to 26,
                "Grid" to 28
            )
        )
        root.addView(bottomRow, FrameLayout.LayoutParams(
            FrameLayout.LayoutParams.MATCH_PARENT,
            FrameLayout.LayoutParams.WRAP_CONTENT,
            Gravity.BOTTOM
        ).apply { bottomMargin = dp(12) })

        setContentView(root)
        root.addOnLayoutChangeListener { _, _, _, _, _, _, _, _, _ -> registerHudRects() }
        root.post { registerHudRects() }
    }

    private fun createToolbarRow(items: List<Pair<String, Int>>): View {
        val row = LinearLayout(this).apply {
            orientation = LinearLayout.HORIZONTAL
            gravity = Gravity.CENTER_VERTICAL
            setPadding(dp(6), dp(5), dp(6), dp(5))
            setBackgroundColor(0xCC171B22.toInt())
        }
        val scroll = HorizontalScrollView(this).apply {
            isHorizontalScrollBarEnabled = false
            addView(row)
        }
        items.forEach { (label, action) ->
            val id = nextHudId++
            val button = Button(this).apply {
                tag = id
                text = label
                isAllCaps = false
                textSize = 11f
                minHeight = dp(40)
                minimumHeight = dp(40)
                setTextColor(Color.WHITE)
                setOnClickListener {
                    nativeOnUiAction(action, 0.0f)
                    nativeGetHudState()
                }
            }
            row.addView(button, LinearLayout.LayoutParams(
                LinearLayout.LayoutParams.WRAP_CONTENT,
                dp(44)
            ).apply { marginEnd = dp(4) })
            hudViews.add(button)
        }
        return scroll
    }

    private fun forwardTouch(event: MotionEvent) {
        if (!surfaceReady) return
        val action = when (event.actionMasked) {
            MotionEvent.ACTION_DOWN, MotionEvent.ACTION_POINTER_DOWN -> 0
            MotionEvent.ACTION_MOVE -> 1
            MotionEvent.ACTION_UP, MotionEvent.ACTION_POINTER_UP -> 2
            else -> 3
        }
        val count = event.pointerCount.coerceAtMost(10)
        val ids = IntArray(count)
        val xs = FloatArray(count)
        val ys = FloatArray(count)
        for (index in 0 until count) {
            ids[index] = event.getPointerId(index)
            xs[index] = event.getX(index)
            ys[index] = event.getY(index)
        }
        nativeOnTouch(action, event.actionIndex.coerceIn(0, (count - 1).coerceAtLeast(0)),
            ids, xs, ys, event.eventTime)
    }

    private fun registerHudRects() {
        if (!::surfaceView.isInitialized || hudViews.isEmpty()) return
        val surfaceLocation = IntArray(2)
        surfaceView.getLocationInWindow(surfaceLocation)
        val rects = ArrayList<Float>(hudViews.size * 5)
        hudViews.forEach { view ->
            if (view.width <= 0 || view.height <= 0 || view.visibility != View.VISIBLE) return@forEach
            val location = IntArray(2)
            view.getLocationInWindow(location)
            val id = (view.tag as? Int) ?: 0
            rects.add(id.toFloat())
            rects.add((location[0] - surfaceLocation[0]).toFloat())
            rects.add((location[1] - surfaceLocation[1]).toFloat())
            rects.add((location[0] - surfaceLocation[0] + view.width).toFloat())
            rects.add((location[1] - surfaceLocation[1] + view.height).toFloat())
        }
        nativeSetHudRects(rects.toFloatArray())
    }

    override fun surfaceCreated(holder: SurfaceHolder) {
        nativeSurfaceCreated(holder.surface, assets)
        surfaceReady = true
        startRenderLoop()
        root.post { registerHudRects() }
    }

    override fun surfaceChanged(holder: SurfaceHolder, format: Int, width: Int, height: Int) {
        nativeSurfaceChanged(width, height)
        registerHudRects()
    }

    override fun surfaceDestroyed(holder: SurfaceHolder) {
        surfaceReady = false
        stopRenderLoop()
        nativeSurfaceDestroyed()
    }

    private fun startRenderLoop() {
        if (renderLoopRunning) return
        renderLoopRunning = true
        frameScheduler.postFrameCallback(this)
    }

    private fun stopRenderLoop() {
        renderLoopRunning = false
        frameScheduler.removeFrameCallback(this)
    }

    override fun doFrame(frameTimeNanos: Long) {
        if (!renderLoopRunning || !surfaceReady) return
        nativeRenderFrame()
        frameScheduler.postFrameCallback(this)
    }

    override fun onResume() {
        super.onResume()
        if (surfaceReady) startRenderLoop()
    }

    override fun onPause() {
        stopRenderLoop()
        super.onPause()
    }

    private fun dp(value: Int): Int = (value * resources.displayMetrics.density).toInt()

    private external fun nativeInit()
    private external fun nativeSurfaceCreated(surface: Surface, assetManager: AssetManager)
    private external fun nativeSurfaceChanged(width: Int, height: Int)
    private external fun nativeSurfaceDestroyed()
    private external fun nativeRenderFrame()
    private external fun nativeOnTouch(
        action: Int,
        changedIndex: Int,
        pointerIds: IntArray,
        xs: FloatArray,
        ys: FloatArray,
        timestampMillis: Long
    )
    private external fun nativeSetHudRects(rects: FloatArray)
    private external fun nativeOnUiAction(action: Int, param: Float): Boolean
    private external fun nativeGetHudState(): String

    companion object {
        init { System.loadLibrary("aether3d") }
    }
}
