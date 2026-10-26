package com.example.reconstruction.viewer

import android.opengl.GLES30

/** The GLSL ES 3.0 programs the 3D view draws with, and compiling them. GL thread only. */
internal object Shaders {

    /** Attribute locations shared by both programs. */
    const val POSITION = 0
    const val COLOR = 1
    const val TEX_COORD = 1

    /** Points and lines: a position, a colour (per vertex, or constant), a point size and a dimming factor. */
    val GEOMETRY_VERTEX = """
        #version 300 es
        uniform mat4 uMvp;
        uniform float uPointSize;
        layout(location = $POSITION) in vec3 aPosition;
        layout(location = $COLOR) in vec4 aColor;
        out vec4 vColor;
        void main() {
            gl_Position = uMvp * vec4(aPosition, 1.0);
            gl_PointSize = uPointSize;
            vColor = aColor;
        }
    """.trimIndent()

    val GEOMETRY_FRAGMENT = """
        #version 300 es
        precision mediump float;
        uniform float uDim;
        in vec4 vColor;
        out vec4 fragColor;
        void main() {
            fragColor = vec4(vColor.rgb * uDim, vColor.a);
        }
    """.trimIndent()

    /** The camera inset: a quad already in clip space, textured from three planes. */
    val INSET_VERTEX = """
        #version 300 es
        layout(location = $POSITION) in vec2 aPosition;
        layout(location = $TEX_COORD) in vec2 aTexCoord;
        out vec2 vTexCoord;
        void main() {
            gl_Position = vec4(aPosition, 0.0, 1.0);
            vTexCoord = aTexCoord;
        }
    """.trimIndent()

    /** I420 to RGB with BT.601 limited-range coefficients, the ones the stream is encoded with. */
    val INSET_FRAGMENT = """
        #version 300 es
        precision mediump float;
        uniform sampler2D uY;
        uniform sampler2D uU;
        uniform sampler2D uV;
        uniform float uDim;
        in vec2 vTexCoord;
        out vec4 fragColor;
        void main() {
            float y = 1.164 * (texture(uY, vTexCoord).r - 16.0 / 255.0);
            float u = texture(uU, vTexCoord).r - 128.0 / 255.0;
            float v = texture(uV, vTexCoord).r - 128.0 / 255.0;
            vec3 rgb = vec3(y + 1.596 * v, y - 0.391 * u - 0.813 * v, y + 2.018 * u);
            fragColor = vec4(clamp(rgb, 0.0, 1.0) * uDim, 1.0);
        }
    """.trimIndent()

    /** Compiles and links a program; throws with the driver's log if either step fails. */
    fun program(vertexSource: String, fragmentSource: String): Int {
        val vertex = compile(GLES30.GL_VERTEX_SHADER, vertexSource)
        val fragment = compile(GLES30.GL_FRAGMENT_SHADER, fragmentSource)
        val program = GLES30.glCreateProgram()
        GLES30.glAttachShader(program, vertex)
        GLES30.glAttachShader(program, fragment)
        GLES30.glLinkProgram(program)
        // The program keeps what it needs; the shaders go once it is linked.
        GLES30.glDeleteShader(vertex)
        GLES30.glDeleteShader(fragment)
        val status = IntArray(1)
        GLES30.glGetProgramiv(program, GLES30.GL_LINK_STATUS, status, 0)
        if (status[0] == 0) {
            val log = GLES30.glGetProgramInfoLog(program)
            GLES30.glDeleteProgram(program)
            throw IllegalStateException("Could not link a shader program: $log")
        }
        return program
    }

    private fun compile(type: Int, source: String): Int {
        val shader = GLES30.glCreateShader(type)
        GLES30.glShaderSource(shader, source)
        GLES30.glCompileShader(shader)
        val status = IntArray(1)
        GLES30.glGetShaderiv(shader, GLES30.GL_COMPILE_STATUS, status, 0)
        if (status[0] == 0) {
            val log = GLES30.glGetShaderInfoLog(shader)
            GLES30.glDeleteShader(shader)
            throw IllegalStateException("Could not compile a shader: $log")
        }
        return shader
    }
}
