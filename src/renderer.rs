use std::sync::{Arc, Mutex};

use bytemuck::{Pod, Zeroable};
use eframe::egui;
use eframe::egui_wgpu::{self, wgpu};
use nalgebra::{Matrix4, Point3, UnitQuaternion, Vector3};

use crate::config::ViewConfig;
use crate::engine::SharedMapData;
use crate::io::PointGpu;

// Use linear-passthrough Rgba8Unorm offscreen target so sRGB-authored Turbo/Viridis
// colormaps and the (15, 19, 25) dark panel background match egui pixel-for-pixel.
const OFFSCREEN_FORMAT: wgpu::TextureFormat = wgpu::TextureFormat::Rgba8Unorm;
const CLEAR_BG_R: f64 = 15.0 / 255.0;
const CLEAR_BG_G: f64 = 19.0 / 255.0;
const CLEAR_BG_B: f64 = 25.0 / 255.0;

#[repr(C)]
#[derive(Clone, Copy, Debug, Pod, Zeroable)]
struct LineVertex {
    pos: [f32; 3],
    color: [f32; 3],
}

#[repr(C)]
#[derive(Clone, Copy, Debug, Pod, Zeroable)]
struct Uniforms {
    mvp: [f32; 16],
    viewport_size: [f32; 2],
    point_size: f32,
    color_mode: i32,
    z_min: f32,
    z_max: f32,
    z_clip_enabled: i32,
    z_clip_min: f32,
    z_clip_max: f32,
    _pad: [f32; 3],
}

/// Interactive Z-up 3D orbit/pan/zoom camera with Vulkan [0, 1] depth clip space.
#[derive(Clone, Debug)]
pub struct Camera3D {
    pub target: [f32; 3],
    pub yaw: f32,
    pub pitch: f32,
    pub distance: f32,
    pub fov_y_deg: f32,
}

impl Default for Camera3D {
    fn default() -> Self {
        Self {
            target: [0.0, 0.0, 0.5],
            yaw: -0.78,
            pitch: 0.55,
            distance: 16.0,
            fov_y_deg: 50.0,
        }
    }
}

impl Camera3D {
    pub fn reset(&mut self) {
        *self = Self::default();
    }

    pub fn set_top_down(&mut self) {
        self.pitch = 1.54;
        self.yaw = -std::f32::consts::FRAC_PI_2;
    }

    pub fn set_side_view(&mut self) {
        self.pitch = 0.08;
        self.yaw = 0.0;
    }

    pub fn set_perspective(&mut self) {
        self.pitch = 0.55;
        self.yaw = -0.78;
    }

    pub fn fit_points(&mut self, pts: &[PointGpu]) {
        if pts.is_empty() {
            self.reset();
            return;
        }
        let mut min = [f32::INFINITY; 3];
        let mut max = [f32::NEG_INFINITY; 3];
        let mut any = false;
        for p in pts {
            if !p.x.is_finite() || !p.y.is_finite() || !p.z.is_finite() {
                continue;
            }
            any = true;
            min[0] = min[0].min(p.x);
            min[1] = min[1].min(p.y);
            min[2] = min[2].min(p.z);
            max[0] = max[0].max(p.x);
            max[1] = max[1].max(p.y);
            max[2] = max[2].max(p.z);
        }
        if !any {
            self.reset();
            return;
        }
        self.target = [
            0.5 * (min[0] + max[0]),
            0.5 * (min[1] + max[1]),
            0.5 * (min[2] + max[2]),
        ];
        let dx = max[0] - min[0];
        let dy = max[1] - min[1];
        let dz = max[2] - min[2];
        let diag = (dx * dx + dy * dy + dz * dz).sqrt().max(2.0);
        self.distance = (diag * 1.15).clamp(2.0, 400.0);
    }

    pub fn orbit(&mut self, dx: f32, dy: f32) {
        self.yaw -= dx * 0.007;
        self.pitch = (self.pitch + dy * 0.007).clamp(-1.55, 1.55);
    }

    pub fn pan(&mut self, dx: f32, dy: f32) {
        let scale = self.distance * 0.0018;
        let cp = self.pitch.cos();
        let eye_dir = Vector3::new(self.yaw.cos() * cp, self.yaw.sin() * cp, self.pitch.sin());
        let forward = -eye_dir.normalize();
        let right = forward.cross(&Vector3::z()).normalize();
        let up = right.cross(&forward).normalize();
        let delta = (-right * dx + up * dy) * scale;
        self.target[0] += delta.x;
        self.target[1] += delta.y;
        self.target[2] += delta.z;
    }

    pub fn zoom(&mut self, scroll_delta: f32) {
        let factor = (-scroll_delta * 0.0018).exp();
        self.distance = (self.distance * factor).clamp(0.5, 600.0);
    }

    /// Model-View-Projection matrix in Vulkan/wgpu clip space (`z in [0, 1]`).
    pub fn mvp(&self, aspect: f32) -> [f32; 16] {
        let cp = self.pitch.cos();
        let sp = self.pitch.sin();
        let eye = Point3::new(
            self.target[0] + self.distance * self.yaw.cos() * cp,
            self.target[1] + self.distance * self.yaw.sin() * cp,
            self.target[2] + self.distance * sp,
        );
        let center = Point3::new(self.target[0], self.target[1], self.target[2]);
        let view = Matrix4::look_at_rh(&eye, &center, &Vector3::z());
        let proj = Matrix4::new_perspective(
            aspect.max(0.1),
            self.fov_y_deg.to_radians(),
            0.05,
            2000.0,
        );
        // Convert OpenGL NDC z in [-1, 1] -> Vulkan/wgpu NDC z in [0, 1]
        let gl_to_vk = Matrix4::new(
            1.0, 0.0, 0.0, 0.0,
            0.0, 1.0, 0.0, 0.0,
            0.0, 0.0, 0.5, 0.5,
            0.0, 0.0, 0.0, 1.0,
        );
        let mvp = gl_to_vk * proj * view;
        let mut out = [0.0f32; 16];
        out.copy_from_slice(mvp.as_slice());
        out
    }
}

// Instanced vertex-buffer point shader: works universally on Vulkan AND GL fallback
// with zero vertex-stage storage-buffer binding limit!
const POINT_WGSL: &str = r#"
struct Uniforms {
    mvp: mat4x4<f32>,
    viewport_size: vec2<f32>,
    point_size: f32,
    color_mode: i32,
    z_min: f32,
    z_max: f32,
    z_clip_enabled: i32,
    z_clip_min: f32,
    z_clip_max: f32,
    _pad0: f32,
    _pad1: f32,
    _pad2: f32,
};

@group(0) @binding(0) var<uniform> u: Uniforms;

struct VsOut {
    @builtin(position) clip_pos: vec4<f32>,
    @location(0) color: vec3<f32>,
    @location(1) quad_uv: vec2<f32>,
};

fn turbo(x_in: f32) -> vec3<f32> {
    let x = clamp(x_in, 0.0, 1.0);
    let kRedVec4   = vec4<f32>(0.13572138, 4.61539260, -42.66032258, 132.13108234);
    let kGreenVec4 = vec4<f32>(0.09140261, 2.19418839, 4.84296658, -14.18503333);
    let kBlueVec4  = vec4<f32>(0.10667330, 12.64194608, -60.58204836, 110.36276771);
    let kRedVec2   = vec2<f32>(-152.94239396, 59.28637943);
    let kGreenVec2 = vec2<f32>(4.27729857, 2.82956604);
    let kBlueVec2  = vec2<f32>(-89.90310912, 27.34824973);
    let v4 = vec4<f32>(1.0, x, x * x, x * x * x);
    let v2 = v4.zw * v4.z;
    return clamp(vec3<f32>(
        dot(v4, kRedVec4)   + dot(v2, kRedVec2),
        dot(v4, kGreenVec4) + dot(v2, kGreenVec2),
        dot(v4, kBlueVec4)  + dot(v2, kBlueVec2)
    ), vec3<f32>(0.0), vec3<f32>(1.0));
}

fn viridis(t_in: f32) -> vec3<f32> {
    let t = clamp(t_in, 0.0, 1.0);
    let c0 = vec3<f32>(0.267, 0.005, 0.329);
    let c1 = vec3<f32>(0.229, 0.322, 0.545);
    let c2 = vec3<f32>(0.127, 0.566, 0.551);
    let c3 = vec3<f32>(0.369, 0.788, 0.382);
    let c4 = vec3<f32>(0.993, 0.906, 0.144);
    if (t < 0.25) { return mix(c0, c1, t * 4.0); }
    if (t < 0.50) { return mix(c1, c2, (t - 0.25) * 4.0); }
    if (t < 0.75) { return mix(c2, c3, (t - 0.50) * 4.0); }
    return mix(c3, c4, (t - 0.75) * 4.0);
}

@vertex
fn vs_main(
    @builtin(vertex_index) v_idx: u32,
    @location(0) pt: vec4<f32>,
) -> VsOut {
    var out: VsOut;
    let p = pt.xyz;
    let inten = pt.w;

    if (u.z_clip_enabled != 0 && (p.z < u.z_clip_min || p.z > u.z_clip_max)) {
        out.clip_pos = vec4<f32>(2.0, 2.0, 2.0, 1.0);
        out.color = vec3<f32>(0.0);
        out.quad_uv = vec2<f32>(2.0, 2.0);
        return out;
    }

    let clip = u.mvp * vec4<f32>(p, 1.0);
    if (clip.w <= 0.001) {
        out.clip_pos = vec4<f32>(2.0, 2.0, 2.0, 1.0);
        out.color = vec3<f32>(0.0);
        out.quad_uv = vec2<f32>(2.0, 2.0);
        return out;
    }

    var corners = array<vec2<f32>, 6>(
        vec2<f32>(-1.0, -1.0),
        vec2<f32>( 1.0, -1.0),
        vec2<f32>( 1.0,  1.0),
        vec2<f32>(-1.0, -1.0),
        vec2<f32>( 1.0,  1.0),
        vec2<f32>(-1.0,  1.0),
    );
    let corner = corners[v_idx];
    let offset_ndc = corner * (u.point_size / max(u.viewport_size, vec2<f32>(1.0))) * clip.w;
    out.clip_pos = vec4<f32>(clip.xy + offset_ndc, clip.z, clip.w);
    out.quad_uv = corner;

    let z_norm = (p.z - u.z_min) / max(u.z_max - u.z_min, 0.05);
    if (u.color_mode == 0) {
        out.color = turbo(z_norm);
    } else if (u.color_mode == 1) {
        out.color = viridis(z_norm);
    } else if (u.color_mode == 2) {
        out.color = turbo(clamp(inten / 180.0, 0.0, 1.0));
    } else if (u.color_mode == 3) {
        out.color = viridis(1.0 - clamp(length(p) / 30.0, 0.0, 1.0));
    } else {
        out.color = vec3<f32>(0.12, 0.88, 0.85);
    }
    return out;
}

@fragment
fn fs_main(in: VsOut) -> @location(0) vec4<f32> {
    let r2 = dot(in.quad_uv, in.quad_uv);
    if (r2 > 1.0) {
        discard;
    }
    let shade = 1.0 - r2 * 0.22;
    return vec4<f32>(in.color * shade, 1.0);
}
"#;

const LINE_WGSL: &str = r#"
struct Uniforms {
    mvp: mat4x4<f32>,
    viewport_size: vec2<f32>,
    point_size: f32,
    color_mode: i32,
    z_min: f32,
    z_max: f32,
    z_clip_enabled: i32,
    z_clip_min: f32,
    z_clip_max: f32,
    _pad0: f32,
    _pad1: f32,
    _pad2: f32,
};

@group(0) @binding(0) var<uniform> u: Uniforms;

struct VsOut {
    @builtin(position) clip_pos: vec4<f32>,
    @location(0) color: vec3<f32>,
};

@vertex
fn vs_main(
    @location(0) pos: vec3<f32>,
    @location(1) color: vec3<f32>,
) -> VsOut {
    var out: VsOut;
    out.clip_pos = u.mvp * vec4<f32>(pos, 1.0);
    out.color = color;
    return out;
}

@fragment
fn fs_main(in: VsOut) -> @location(0) vec4<f32> {
    return vec4<f32>(in.color, 1.0);
}
"#;

const BLIT_WGSL_PASSTHROUGH: &str = r#"
@group(0) @binding(0) var t_scene: texture_2d<f32>;
@group(0) @binding(1) var s_scene: sampler;

struct VsOut {
    @builtin(position) pos: vec4<f32>,
    @location(0) uv: vec2<f32>,
};

@vertex
fn vs_main(@builtin(vertex_index) v_idx: u32) -> VsOut {
    var positions = array<vec2<f32>, 3>(
        vec2<f32>(-1.0, -1.0),
        vec2<f32>( 3.0, -1.0),
        vec2<f32>(-1.0,  3.0),
    );
    let p = positions[v_idx];
    var out: VsOut;
    out.pos = vec4<f32>(p, 0.0, 1.0);
    out.uv = vec2<f32>(p.x * 0.5 + 0.5, 0.5 - p.y * 0.5);
    return out;
}

@fragment
fn fs_main(in: VsOut) -> @location(0) vec4<f32> {
    return textureSample(t_scene, s_scene, in.uv);
}
"#;

const BLIT_WGSL_TO_SRGB_TARGET: &str = r#"
@group(0) @binding(0) var t_scene: texture_2d<f32>;
@group(0) @binding(1) var s_scene: sampler;

struct VsOut {
    @builtin(position) pos: vec4<f32>,
    @location(0) uv: vec2<f32>,
};

@vertex
fn vs_main(@builtin(vertex_index) v_idx: u32) -> VsOut {
    var positions = array<vec2<f32>, 3>(
        vec2<f32>(-1.0, -1.0),
        vec2<f32>( 3.0, -1.0),
        vec2<f32>(-1.0,  3.0),
    );
    let p = positions[v_idx];
    var out: VsOut;
    out.pos = vec4<f32>(p, 0.0, 1.0);
    out.uv = vec2<f32>(p.x * 0.5 + 0.5, 0.5 - p.y * 0.5);
    return out;
}

fn srgb_to_linear(c: vec3<f32>) -> vec3<f32> {
    let low = c / 12.92;
    let high = pow((c + vec3<f32>(0.055)) / 1.055, vec3<f32>(2.4));
    return select(high, low, c <= vec3<f32>(0.04045));
}

@fragment
fn fs_main(in: VsOut) -> @location(0) vec4<f32> {
    let c = textureSample(t_scene, s_scene, in.uv);
    return vec4<f32>(srgb_to_linear(c.rgb), c.a);
}
"#;

struct OffscreenTarget {
    width: u32,
    height: u32,
    msaa_view: Option<wgpu::TextureView>,
    resolve_view: wgpu::TextureView,
    depth_view: wgpu::TextureView,
    blit_bind_group: wgpu::BindGroup,
}

enum PointUpload {
    None,
    Append { offset: usize, data: Vec<PointGpu>, total_len: usize },
    Replace { data: Vec<PointGpu> },
}

struct FrameSnapshot {
    upload: PointUpload,
    version: u64,
    full_sync_epoch: u64,
    trajectory: Vec<[f32; 3]>,
    loop_links: Vec<([f32; 3], [f32; 3])>,
    sensor_pos: [f64; 3],
    sensor_quat: [f64; 4],
    z_min: f32,
    z_max: f32,
}

pub struct VulkanPointCloudRenderer {
    point_pipeline: wgpu::RenderPipeline,
    line_pipeline: wgpu::RenderPipeline,
    blit_pipeline: wgpu::RenderPipeline,
    blit_bgl: wgpu::BindGroupLayout,
    blit_sampler: wgpu::Sampler,
    uniform_buf: wgpu::Buffer,
    uniform_bind_group: wgpu::BindGroup,
    point_buf: wgpu::Buffer,
    point_capacity: usize,
    point_count: u32,
    uploaded_version: u64,
    uploaded_epoch: u64,
    uploaded_count: usize,
    line_buf: wgpu::Buffer,
    line_capacity: usize,
    line_count: u32,
    sample_count: u32,
    max_point_capacity: usize,
    max_line_capacity: usize,
    max_texture_dim: u32,
    target: Option<OffscreenTarget>,
}

impl VulkanPointCloudRenderer {
    pub fn new(
        adapter: &wgpu::Adapter,
        device: &wgpu::Device,
        target_format: wgpu::TextureFormat,
    ) -> Self {
        let color_msaa = adapter
            .get_texture_format_features(OFFSCREEN_FORMAT)
            .flags
            .contains(wgpu::TextureFormatFeatureFlags::MULTISAMPLE_X4);
        let depth_msaa = adapter
            .get_texture_format_features(wgpu::TextureFormat::Depth32Float)
            .flags
            .contains(wgpu::TextureFormatFeatureFlags::MULTISAMPLE_X4);
        let sample_count = if color_msaa && depth_msaa { 4 } else { 1 };

        let limits = device.limits();
        let max_buf = limits.max_buffer_size as usize;
        let max_point_capacity = (max_buf / std::mem::size_of::<PointGpu>())
            .min(u32::MAX as usize)
            .max(1);
        let max_line_capacity = (max_buf / std::mem::size_of::<LineVertex>())
            .min(u32::MAX as usize)
            .max(1);
        let max_texture_dim = limits.max_texture_dimension_2d.max(1);

        let uniform_buf = device.create_buffer(&wgpu::BufferDescriptor {
            label: Some("livox_uniforms"),
            size: std::mem::size_of::<Uniforms>() as u64,
            usage: wgpu::BufferUsages::UNIFORM | wgpu::BufferUsages::COPY_DST,
            mapped_at_creation: false,
        });

        let init_cap = 65_536usize.min(max_point_capacity);
        let point_buf = device.create_buffer(&wgpu::BufferDescriptor {
            label: Some("livox_points_instance_vbo"),
            size: (init_cap * std::mem::size_of::<PointGpu>()) as u64,
            usage: wgpu::BufferUsages::VERTEX | wgpu::BufferUsages::COPY_DST,
            mapped_at_creation: false,
        });

        let line_cap = 16_384usize.min(max_line_capacity);
        let line_buf = device.create_buffer(&wgpu::BufferDescriptor {
            label: Some("livox_lines_vbo"),
            size: (line_cap * std::mem::size_of::<LineVertex>()) as u64,
            usage: wgpu::BufferUsages::VERTEX | wgpu::BufferUsages::COPY_DST,
            mapped_at_creation: false,
        });

        // Shared uniform bind group layout for both point and line pipelines
        let uniform_bgl = device.create_bind_group_layout(&wgpu::BindGroupLayoutDescriptor {
            label: Some("livox_uniform_bgl"),
            entries: &[wgpu::BindGroupLayoutEntry {
                binding: 0,
                visibility: wgpu::ShaderStages::VERTEX,
                ty: wgpu::BindingType::Buffer {
                    ty: wgpu::BufferBindingType::Uniform,
                    has_dynamic_offset: false,
                    min_binding_size: None,
                },
                count: None,
            }],
        });
        let uniform_bind_group = device.create_bind_group(&wgpu::BindGroupDescriptor {
            label: Some("livox_uniform_bg"),
            layout: &uniform_bgl,
            entries: &[wgpu::BindGroupEntry {
                binding: 0,
                resource: uniform_buf.as_entire_binding(),
            }],
        });

        let scene_pl = device.create_pipeline_layout(&wgpu::PipelineLayoutDescriptor {
            label: Some("livox_scene_pl"),
            bind_group_layouts: &[&uniform_bgl],
            push_constant_ranges: &[],
        });

        let point_shader = device.create_shader_module(wgpu::ShaderModuleDescriptor {
            label: Some("livox_point_wgsl"),
            source: wgpu::ShaderSource::Wgsl(POINT_WGSL.into()),
        });
        let point_pipeline = device.create_render_pipeline(&wgpu::RenderPipelineDescriptor {
            label: Some("livox_point_pipeline"),
            layout: Some(&scene_pl),
            vertex: wgpu::VertexState {
                module: &point_shader,
                entry_point: Some("vs_main"),
                buffers: &[wgpu::VertexBufferLayout {
                    array_stride: std::mem::size_of::<PointGpu>() as u64,
                    step_mode: wgpu::VertexStepMode::Instance,
                    attributes: &[wgpu::VertexAttribute {
                        format: wgpu::VertexFormat::Float32x4,
                        offset: 0,
                        shader_location: 0,
                    }],
                }],
                compilation_options: Default::default(),
            },
            fragment: Some(wgpu::FragmentState {
                module: &point_shader,
                entry_point: Some("fs_main"),
                targets: &[Some(wgpu::ColorTargetState {
                    format: OFFSCREEN_FORMAT,
                    blend: Some(wgpu::BlendState::REPLACE),
                    write_mask: wgpu::ColorWrites::ALL,
                })],
                compilation_options: Default::default(),
            }),
            primitive: wgpu::PrimitiveState {
                topology: wgpu::PrimitiveTopology::TriangleList,
                ..Default::default()
            },
            depth_stencil: Some(wgpu::DepthStencilState {
                format: wgpu::TextureFormat::Depth32Float,
                depth_write_enabled: true,
                depth_compare: wgpu::CompareFunction::Less,
                stencil: Default::default(),
                bias: Default::default(),
            }),
            multisample: wgpu::MultisampleState {
                count: sample_count,
                mask: !0,
                alpha_to_coverage_enabled: false,
            },
            multiview: None,
            cache: None,
        });

        let line_shader = device.create_shader_module(wgpu::ShaderModuleDescriptor {
            label: Some("livox_line_wgsl"),
            source: wgpu::ShaderSource::Wgsl(LINE_WGSL.into()),
        });
        let line_pipeline = device.create_render_pipeline(&wgpu::RenderPipelineDescriptor {
            label: Some("livox_line_pipeline"),
            layout: Some(&scene_pl),
            vertex: wgpu::VertexState {
                module: &line_shader,
                entry_point: Some("vs_main"),
                buffers: &[wgpu::VertexBufferLayout {
                    array_stride: std::mem::size_of::<LineVertex>() as u64,
                    step_mode: wgpu::VertexStepMode::Vertex,
                    attributes: &[
                        wgpu::VertexAttribute {
                            format: wgpu::VertexFormat::Float32x3,
                            offset: 0,
                            shader_location: 0,
                        },
                        wgpu::VertexAttribute {
                            format: wgpu::VertexFormat::Float32x3,
                            offset: 12,
                            shader_location: 1,
                        },
                    ],
                }],
                compilation_options: Default::default(),
            },
            fragment: Some(wgpu::FragmentState {
                module: &line_shader,
                entry_point: Some("fs_main"),
                targets: &[Some(wgpu::ColorTargetState {
                    format: OFFSCREEN_FORMAT,
                    blend: Some(wgpu::BlendState::REPLACE),
                    write_mask: wgpu::ColorWrites::ALL,
                })],
                compilation_options: Default::default(),
            }),
            primitive: wgpu::PrimitiveState {
                topology: wgpu::PrimitiveTopology::LineList,
                ..Default::default()
            },
            depth_stencil: Some(wgpu::DepthStencilState {
                format: wgpu::TextureFormat::Depth32Float,
                depth_write_enabled: true,
                depth_compare: wgpu::CompareFunction::Less,
                stencil: Default::default(),
                bias: Default::default(),
            }),
            multisample: wgpu::MultisampleState {
                count: sample_count,
                mask: !0,
                alpha_to_coverage_enabled: false,
            },
            multiview: None,
            cache: None,
        });

        // Blit pipeline (renders resolved offscreen 3D texture into egui's render pass)
        let blit_bgl = device.create_bind_group_layout(&wgpu::BindGroupLayoutDescriptor {
            label: Some("livox_blit_bgl"),
            entries: &[
                wgpu::BindGroupLayoutEntry {
                    binding: 0,
                    visibility: wgpu::ShaderStages::FRAGMENT,
                    ty: wgpu::BindingType::Texture {
                        sample_type: wgpu::TextureSampleType::Float { filterable: true },
                        view_dimension: wgpu::TextureViewDimension::D2,
                        multisampled: false,
                    },
                    count: None,
                },
                wgpu::BindGroupLayoutEntry {
                    binding: 1,
                    visibility: wgpu::ShaderStages::FRAGMENT,
                    ty: wgpu::BindingType::Sampler(wgpu::SamplerBindingType::Filtering),
                    count: None,
                },
            ],
        });
        let blit_sampler = device.create_sampler(&wgpu::SamplerDescriptor {
            label: Some("livox_blit_sampler"),
            mag_filter: wgpu::FilterMode::Linear,
            min_filter: wgpu::FilterMode::Linear,
            ..Default::default()
        });
        let blit_src = if target_format.is_srgb() {
            BLIT_WGSL_TO_SRGB_TARGET
        } else {
            BLIT_WGSL_PASSTHROUGH
        };
        let blit_shader = device.create_shader_module(wgpu::ShaderModuleDescriptor {
            label: Some("livox_blit_wgsl"),
            source: wgpu::ShaderSource::Wgsl(blit_src.into()),
        });
        let blit_pl = device.create_pipeline_layout(&wgpu::PipelineLayoutDescriptor {
            label: Some("livox_blit_pl"),
            bind_group_layouts: &[&blit_bgl],
            push_constant_ranges: &[],
        });
        let blit_pipeline = device.create_render_pipeline(&wgpu::RenderPipelineDescriptor {
            label: Some("livox_blit_pipeline"),
            layout: Some(&blit_pl),
            vertex: wgpu::VertexState {
                module: &blit_shader,
                entry_point: Some("vs_main"),
                buffers: &[],
                compilation_options: Default::default(),
            },
            fragment: Some(wgpu::FragmentState {
                module: &blit_shader,
                entry_point: Some("fs_main"),
                targets: &[Some(wgpu::ColorTargetState {
                    format: target_format,
                    blend: Some(wgpu::BlendState::REPLACE),
                    write_mask: wgpu::ColorWrites::ALL,
                })],
                compilation_options: Default::default(),
            }),
            primitive: wgpu::PrimitiveState {
                topology: wgpu::PrimitiveTopology::TriangleList,
                ..Default::default()
            },
            depth_stencil: None,
            multisample: wgpu::MultisampleState::default(),
            multiview: None,
            cache: None,
        });

        Self {
            point_pipeline,
            line_pipeline,
            blit_pipeline,
            blit_bgl,
            blit_sampler,
            uniform_buf,
            uniform_bind_group,
            point_buf,
            point_capacity: init_cap,
            point_count: 0,
            uploaded_version: u64::MAX,
            uploaded_epoch: u64::MAX,
            uploaded_count: 0,
            line_buf,
            line_capacity: line_cap,
            line_count: 0,
            sample_count,
            max_point_capacity,
            max_line_capacity,
            max_texture_dim,
            target: None,
        }
    }

    pub fn sample_count(&self) -> u32 {
        self.sample_count
    }

    fn ensure_target(&mut self, device: &wgpu::Device, width: u32, height: u32) {
        let w = width.clamp(1, self.max_texture_dim);
        let h = height.clamp(1, self.max_texture_dim);
        if let Some(t) = &self.target {
            if t.width == w && t.height == h {
                return;
            }
        }
        let extent = wgpu::Extent3d {
            width: w,
            height: h,
            depth_or_array_layers: 1,
        };
        let msaa_view = if self.sample_count > 1 {
            let msaa_tex = device.create_texture(&wgpu::TextureDescriptor {
                label: Some("livox_3d_msaa"),
                size: extent,
                mip_level_count: 1,
                sample_count: self.sample_count,
                dimension: wgpu::TextureDimension::D2,
                format: OFFSCREEN_FORMAT,
                usage: wgpu::TextureUsages::RENDER_ATTACHMENT,
                view_formats: &[],
            });
            Some(msaa_tex.create_view(&Default::default()))
        } else {
            None
        };
        let resolve_tex = device.create_texture(&wgpu::TextureDescriptor {
            label: Some("livox_3d_resolve"),
            size: extent,
            mip_level_count: 1,
            sample_count: 1,
            dimension: wgpu::TextureDimension::D2,
            format: OFFSCREEN_FORMAT,
            usage: wgpu::TextureUsages::RENDER_ATTACHMENT | wgpu::TextureUsages::TEXTURE_BINDING,
            view_formats: &[],
        });
        let depth_tex = device.create_texture(&wgpu::TextureDescriptor {
            label: Some("livox_3d_depth"),
            size: extent,
            mip_level_count: 1,
            sample_count: self.sample_count,
            dimension: wgpu::TextureDimension::D2,
            format: wgpu::TextureFormat::Depth32Float,
            usage: wgpu::TextureUsages::RENDER_ATTACHMENT,
            view_formats: &[],
        });
        let resolve_view = resolve_tex.create_view(&Default::default());
        let depth_view = depth_tex.create_view(&Default::default());
        let blit_bind_group = device.create_bind_group(&wgpu::BindGroupDescriptor {
            label: Some("livox_blit_bg"),
            layout: &self.blit_bgl,
            entries: &[
                wgpu::BindGroupEntry {
                    binding: 0,
                    resource: wgpu::BindingResource::TextureView(&resolve_view),
                },
                wgpu::BindGroupEntry {
                    binding: 1,
                    resource: wgpu::BindingResource::Sampler(&self.blit_sampler),
                },
            ],
        });
        self.target = Some(OffscreenTarget {
            width: w,
            height: h,
            msaa_view,
            resolve_view,
            depth_view,
            blit_bind_group,
        });
    }

    fn snapshot_shared(&self, shared: &Arc<Mutex<SharedMapData>>, view: &ViewConfig) -> FrameSnapshot {
        let s = shared.lock().unwrap_or_else(|e| e.into_inner());
        let upload = if s.version == self.uploaded_version {
            PointUpload::None
        } else if s.full_sync_epoch == self.uploaded_epoch
            && s.points.len() >= self.uploaded_count
            && s.points.len() <= self.point_capacity
            && self.uploaded_count <= self.max_point_capacity
        {
            let target_len = s.points.len().min(self.max_point_capacity);
            let data = if target_len > self.uploaded_count {
                s.points[self.uploaded_count..target_len].to_vec()
            } else {
                Vec::new()
            };
            PointUpload::Append {
                offset: self.uploaded_count,
                data,
                total_len: target_len,
            }
        } else {
            let count = s.points.len().min(self.max_point_capacity);
            PointUpload::Replace {
                data: s.points[..count].to_vec(),
            }
        };

        FrameSnapshot {
            upload,
            version: s.version,
            full_sync_epoch: s.full_sync_epoch,
            trajectory: if view.show_trajectory {
                s.trajectory.clone()
            } else {
                Vec::new()
            },
            loop_links: if view.show_loop_closures {
                s.loop_links.clone()
            } else {
                Vec::new()
            },
            sensor_pos: s.telemetry.pos,
            sensor_quat: s.telemetry.quat,
            z_min: s.telemetry.z_min,
            z_max: s.telemetry.z_max,
        }
    }

    #[allow(clippy::too_many_arguments)]
    fn render_offscreen(
        &mut self,
        device: &wgpu::Device,
        queue: &wgpu::Queue,
        encoder: &mut wgpu::CommandEncoder,
        width: u32,
        height: u32,
        pixels_per_point: f32,
        mvp: [f32; 16],
        snap: &FrameSnapshot,
        view: &ViewConfig,
    ) {
        self.ensure_target(device, width, height);

        // 1) Incremental or full upload to GPU instanced vertex buffer (respecting max_buffer_size)
        match &snap.upload {
            PointUpload::None => {}
            PointUpload::Append {
                offset,
                data,
                total_len,
            } => {
                if !data.is_empty() {
                    let byte_offset = (*offset * std::mem::size_of::<PointGpu>()) as u64;
                    queue.write_buffer(&self.point_buf, byte_offset, bytemuck::cast_slice(data));
                }
                self.point_count = *total_len as u32;
                self.uploaded_count = *total_len;
                self.uploaded_version = snap.version;
                self.uploaded_epoch = snap.full_sync_epoch;
            }
            PointUpload::Replace { data } => {
                let needed = data.len().min(self.max_point_capacity);
                if needed > self.point_capacity {
                    let grown = needed.saturating_add(needed / 2).max(65_536);
                    let new_cap = grown.min(self.max_point_capacity);
                    self.point_buf = device.create_buffer(&wgpu::BufferDescriptor {
                        label: Some("livox_points_instance_vbo"),
                        size: (new_cap * std::mem::size_of::<PointGpu>()) as u64,
                        usage: wgpu::BufferUsages::VERTEX | wgpu::BufferUsages::COPY_DST,
                        mapped_at_creation: false,
                    });
                    self.point_capacity = new_cap;
                }
                if needed > 0 {
                    queue.write_buffer(
                        &self.point_buf,
                        0,
                        bytemuck::cast_slice(&data[..needed]),
                    );
                }
                self.point_count = needed as u32;
                self.uploaded_count = needed;
                self.uploaded_version = snap.version;
                self.uploaded_epoch = snap.full_sync_epoch;
            }
        }

        // 2) Build helper lines (grid + axes + trajectory + loop links + sensor pose)
        let mut lines: Vec<LineVertex> = Vec::with_capacity(
            1024 + snap.trajectory.len() * 2 + snap.loop_links.len() * 2,
        );

        if view.show_grid {
            let ext = view.grid_extent.clamp(5, 100);
            let ext_f = ext as f32;
            for i in -ext..=ext {
                let v = i as f32;
                let col = if i == 0 {
                    [0.24, 0.29, 0.36]
                } else if i % 5 == 0 {
                    [0.17, 0.21, 0.27]
                } else {
                    [0.11, 0.14, 0.18]
                };
                lines.push(LineVertex { pos: [v, -ext_f, 0.0], color: col });
                lines.push(LineVertex { pos: [v, ext_f, 0.0], color: col });
                lines.push(LineVertex { pos: [-ext_f, v, 0.0], color: col });
                lines.push(LineVertex { pos: [ext_f, v, 0.0], color: col });
            }
        }

        if view.show_axes {
            let len = 1.8f32;
            lines.push(LineVertex { pos: [0.0, 0.0, 0.002], color: [0.95, 0.25, 0.25] });
            lines.push(LineVertex { pos: [len, 0.0, 0.002], color: [0.95, 0.25, 0.25] });
            lines.push(LineVertex { pos: [0.0, 0.0, 0.002], color: [0.22, 0.90, 0.35] });
            lines.push(LineVertex { pos: [0.0, len, 0.002], color: [0.22, 0.90, 0.35] });
            lines.push(LineVertex { pos: [0.0, 0.0, 0.002], color: [0.25, 0.55, 1.0] });
            lines.push(LineVertex { pos: [0.0, 0.0, len], color: [0.25, 0.55, 1.0] });
        }

        if view.show_trajectory && snap.trajectory.len() >= 2 {
            let traj_col = [1.0, 0.72, 0.15];
            for pair in snap.trajectory.windows(2) {
                let a = pair[0];
                let b = pair[1];
                // Skip NaN break markers inserted at relocalization jumps
                if !a[0].is_finite()
                    || !a[1].is_finite()
                    || !a[2].is_finite()
                    || !b[0].is_finite()
                    || !b[1].is_finite()
                    || !b[2].is_finite()
                {
                    continue;
                }
                lines.push(LineVertex { pos: a, color: traj_col });
                lines.push(LineVertex { pos: b, color: traj_col });
            }
        }

        if view.show_loop_closures && !snap.loop_links.is_empty() {
            let loop_col = [0.10, 0.96, 0.55];
            for &(a, b) in &snap.loop_links {
                lines.push(LineVertex { pos: a, color: loop_col });
                lines.push(LineVertex { pos: b, color: loop_col });
            }
        }

        if view.show_sensor_pose {
            let sp = snap.sensor_pos;
            let sq = snap.sensor_quat;
            if sp.iter().all(|v| v.is_finite()) && sq.iter().all(|v| v.is_finite()) {
                let p = Vector3::new(sp[0] as f32, sp[1] as f32, sp[2] as f32);
                let q = UnitQuaternion::from_quaternion(nalgebra::Quaternion::new(
                    sq[0] as f32,
                    sq[1] as f32,
                    sq[2] as f32,
                    sq[3] as f32,
                ));
                let ax_len = 0.75f32;
                let px = p + q * Vector3::new(ax_len, 0.0, 0.0);
                let py = p + q * Vector3::new(0.0, ax_len, 0.0);
                let pz = p + q * Vector3::new(0.0, 0.0, ax_len);
                let p_arr = [p.x, p.y, p.z];
                lines.push(LineVertex { pos: p_arr, color: [1.0, 0.2, 0.2] });
                lines.push(LineVertex { pos: [px.x, px.y, px.z], color: [1.0, 0.2, 0.2] });
                lines.push(LineVertex { pos: p_arr, color: [0.2, 1.0, 0.3] });
                lines.push(LineVertex { pos: [py.x, py.y, py.z], color: [0.2, 1.0, 0.3] });
                lines.push(LineVertex { pos: p_arr, color: [0.2, 0.6, 1.0] });
                lines.push(LineVertex { pos: [pz.x, pz.y, pz.z], color: [0.2, 0.6, 1.0] });

                let c = [0.0, 0.92, 0.82];
                let r = 0.16f32;
                let corners = [
                    p + q * Vector3::new(r, r, 0.0),
                    p + q * Vector3::new(-r, r, 0.0),
                    p + q * Vector3::new(-r, -r, 0.0),
                    p + q * Vector3::new(r, -r, 0.0),
                ];
                let top = p + q * Vector3::new(0.0, 0.0, r * 1.4);
                let top_arr = [top.x, top.y, top.z];
                for i in 0..4 {
                    let a = corners[i];
                    let b = corners[(i + 1) % 4];
                    lines.push(LineVertex { pos: [a.x, a.y, a.z], color: c });
                    lines.push(LineVertex { pos: [b.x, b.y, b.z], color: c });
                    lines.push(LineVertex { pos: [a.x, a.y, a.z], color: c });
                    lines.push(LineVertex { pos: top_arr, color: c });
                }
            }
        }

        // Keep even vertex count for LineList and respect device max_buffer_size
        let max_lines = self.max_line_capacity & !1usize;
        if lines.len() > max_lines {
            lines.truncate(max_lines);
        }
        if lines.len() > self.line_capacity {
            let new_cap = lines
                .len()
                .saturating_add(lines.len() / 2)
                .max(16_384)
                .min(self.max_line_capacity);
            self.line_buf = device.create_buffer(&wgpu::BufferDescriptor {
                label: Some("livox_lines_vbo"),
                size: (new_cap * std::mem::size_of::<LineVertex>()) as u64,
                usage: wgpu::BufferUsages::VERTEX | wgpu::BufferUsages::COPY_DST,
                mapped_at_creation: false,
            });
            self.line_capacity = new_cap;
        }
        if !lines.is_empty() {
            queue.write_buffer(&self.line_buf, 0, bytemuck::cast_slice(&lines));
        }
        self.line_count = lines.len() as u32;

        // 3) Upload uniforms (scaling point_size by DPI pixels_per_point)
        let target = self.target.as_ref().unwrap();
        let (z_min, z_max) = if view.auto_color_range {
            (snap.z_min, snap.z_max)
        } else {
            (view.color_z_min, view.color_z_max)
        };
        let uniforms = Uniforms {
            mvp,
            viewport_size: [target.width as f32, target.height as f32],
            point_size: (view.point_size * pixels_per_point.max(0.5)).clamp(1.0, 32.0),
            color_mode: view.color_mode.as_i32(),
            z_min,
            z_max,
            z_clip_enabled: i32::from(view.z_clip_enabled),
            z_clip_min: view.z_clip_min.min(view.z_clip_max),
            z_clip_max: view.z_clip_max.max(view.z_clip_min),
            _pad: [0.0; 3],
        };
        queue.write_buffer(&self.uniform_buf, 0, bytemuck::bytes_of(&uniforms));

        // 4) Execute offscreen MSAA/1x + Depth32Float Vulkan 3D render pass
        let (color_view, resolve_target, store_op) = match &target.msaa_view {
            Some(msaa) => (msaa, Some(&target.resolve_view), wgpu::StoreOp::Discard),
            None => (&target.resolve_view, None, wgpu::StoreOp::Store),
        };
        let mut rpass = encoder.begin_render_pass(&wgpu::RenderPassDescriptor {
            label: Some("livox_3d_pass"),
            color_attachments: &[Some(wgpu::RenderPassColorAttachment {
                view: color_view,
                resolve_target,
                ops: wgpu::Operations {
                    load: wgpu::LoadOp::Clear(wgpu::Color {
                        r: CLEAR_BG_R,
                        g: CLEAR_BG_G,
                        b: CLEAR_BG_B,
                        a: 1.0,
                    }),
                    store: store_op,
                },
            })],
            depth_stencil_attachment: Some(wgpu::RenderPassDepthStencilAttachment {
                view: &target.depth_view,
                depth_ops: Some(wgpu::Operations {
                    load: wgpu::LoadOp::Clear(1.0),
                    store: wgpu::StoreOp::Discard,
                }),
                stencil_ops: None,
            }),
            timestamp_writes: None,
            occlusion_query_set: None,
        });

        if self.line_count > 0 {
            rpass.set_pipeline(&self.line_pipeline);
            rpass.set_bind_group(0, &self.uniform_bind_group, &[]);
            rpass.set_vertex_buffer(0, self.line_buf.slice(..));
            rpass.draw(0..self.line_count, 0..1);
        }

        if self.point_count > 0 {
            rpass.set_pipeline(&self.point_pipeline);
            rpass.set_bind_group(0, &self.uniform_bind_group, &[]);
            rpass.set_vertex_buffer(0, self.point_buf.slice(..));
            rpass.draw(0..6, 0..self.point_count);
        }
    }

    fn blit_to_egui(&self, rpass: &mut wgpu::RenderPass<'_>) {
        let Some(target) = &self.target else {
            return;
        };
        rpass.set_pipeline(&self.blit_pipeline);
        rpass.set_bind_group(0, &target.blit_bind_group, &[]);
        rpass.draw(0..3, 0..1);
    }
}

struct PointCloudCallback {
    viewport_px: [u32; 2],
    pixels_per_point: f32,
    mvp: [f32; 16],
    view_cfg: ViewConfig,
    shared: Arc<Mutex<SharedMapData>>,
}

impl egui_wgpu::CallbackTrait for PointCloudCallback {
    fn prepare(
        &self,
        device: &wgpu::Device,
        queue: &wgpu::Queue,
        _screen_descriptor: &egui_wgpu::ScreenDescriptor,
        egui_encoder: &mut wgpu::CommandEncoder,
        callback_resources: &mut egui_wgpu::CallbackResources,
    ) -> Vec<wgpu::CommandBuffer> {
        if let Some(renderer) = callback_resources.get_mut::<VulkanPointCloudRenderer>() {
            // Snapshot shared data quickly and release mutex BEFORE any GPU work!
            let snap = renderer.snapshot_shared(&self.shared, &self.view_cfg);
            renderer.render_offscreen(
                device,
                queue,
                egui_encoder,
                self.viewport_px[0],
                self.viewport_px[1],
                self.pixels_per_point,
                self.mvp,
                &snap,
                &self.view_cfg,
            );
        }
        Vec::new()
    }

    fn paint(
        &self,
        _info: egui::PaintCallbackInfo,
        render_pass: &mut wgpu::RenderPass<'static>,
        callback_resources: &egui_wgpu::CallbackResources,
    ) {
        if let Some(renderer) = callback_resources.get::<VulkanPointCloudRenderer>() {
            renderer.blit_to_egui(render_pass);
        }
    }
}

pub fn make_paint_callback(
    rect: egui::Rect,
    pixels_per_point: f32,
    shared: Arc<Mutex<SharedMapData>>,
    mvp: [f32; 16],
    view_cfg: ViewConfig,
) -> egui::PaintCallback {
    let w = (rect.width() * pixels_per_point).round().max(1.0) as u32;
    let h = (rect.height() * pixels_per_point).round().max(1.0) as u32;
    egui_wgpu::Callback::new_paint_callback(
        rect,
        PointCloudCallback {
            viewport_px: [w, h],
            pixels_per_point,
            mvp,
            view_cfg,
            shared,
        },
    )
}
