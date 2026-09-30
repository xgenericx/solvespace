//-----------------------------------------------------------------------------
// Indexed Mesh rendering shader
//
// Copyright 2016 Aleksey Egorov
//-----------------------------------------------------------------------------
uniform vec4 color;
uniform sampler2D texture_;

varying vec2 fragTex;

void main() {
    float alpha = texture2D(texture_, fragTex).TEX_ALPHA;
    // As for a texture with colour: where nothing's drawn, nothing, not even
    // depth, so that text hides nothing behind the gaps between its strokes.
    if(alpha == 0.0) discard;
    gl_FragColor = vec4(color.rgb, color.a * alpha);
}
