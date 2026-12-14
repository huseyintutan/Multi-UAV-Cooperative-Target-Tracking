"""Split screen: the three MIUS and the TF-X at the same time (F4, or "split" for main.py).

Every aircraft has its own camera and is drawn into its own half size frame
buffer; the four pictures are then put side by side in the window. The sea has
no reflections here, that would double the number of scenes to draw.
F2 changes the direction of all four cameras.
"""
from math import dist

import harfang as hg

from overlays import Overlays
from SmartCamera import SmartCamera
from Sprites import Sprite

VIEWS = ("back", "left", "front", "right")
WINDOW_VIEW = 200  # drawing pass of the finished window, after all others and before ImGui (255)
GAP = 2  # pixels between the pictures
# The colours of the dashboard, lighter because they are read against the sky
COLORS = ((0.65, 0.85, 1.0), (1.0, 0.72, 0.45), (0.55, 1.0, 0.75), (1.0, 1.0, 1.0))


class NoShake:
    """In place of the camera noise: that one takes numbers from the global random
    generator, so looking at the flight would change a repeatable one."""

    def temporal_Perlin_noise(self, dts):
        return 0.0


def choose(allies, enemies):
    """At most four aircraft, the first target is always among them."""
    return [*allies[:3], *enemies][:4]


def corner(index, width, height):
    """Lower left corner in the window of picture 0 to 3: top left, top right, bottom left, bottom right."""
    return index % 2 * (width // 2), (1 - index // 2) * (height // 2)


def title(aircraft, target):
    text = "%s %s   %d km/h   %d m" % (aircraft.model_name, aircraft.name.split("_")[-1],
                                       aircraft.get_linear_speed() * 3.6, aircraft.get_altitude())
    link = getattr(aircraft, "flight_link", None)
    if link is not None and link.position is not None:
        flight = link.instruments()
        text += "   M %.2f   %.1f g" % (flight["mach"], flight["load_factor"])
    if target is not None and target is not aircraft:
        a, b = (x.get_parent_node().GetTransform().GetPos() for x in (aircraft, target))
        text += "   target %d m" % dist((a.x, a.y, a.z), (b.x, b.y, b.z))
    return text


class SplitView:
    def __init__(self, scene, resolution, antialiasing):
        self.width, self.height = int(resolution.x), int(resolution.y)
        self.size = hg.Vec2(self.width // 2, self.height // 2)
        self.cameras, self.controls, self.buffers = [], [], []
        for i in range(4):
            self.cameras.append(hg.CreateCamera(scene, hg.TranslationMat4(hg.Vec3(0, 0, 0)), 1, 10000))
            control = SmartCamera(SmartCamera.TYPE_TRACKING)
            control.noise_x = control.noise_y = control.noise_z = NoShake()
            self.controls.append(control)
            self.buffers.append(hg.CreateFrameBuffer(int(self.size.x), int(self.size.y), hg.TF_RGBA8, hg.TF_D32F,
                                                     antialiasing, "frameBuffer_split_%d" % i))
        self.active = False
        self.ready = False  # update() was called for this frame
        self.passes = 0  # drawing passes of the last split frame
        self.view = 0
        self.aircraft = []
        self.target = None

    def update(self, main, dts):
        """Once per step while a mission is flown."""
        if main.keyboard.Pressed(hg.K_F4):
            self.active = not self.active
            self.aircraft = []
        if not self.active:
            return
        aircraft = choose(main.players_allies, main.players_ennemies)
        self.target = main.players_ennemies[0] if main.players_ennemies else None
        if aircraft != self.aircraft:
            self.aircraft = aircraft
            self.start(main.camera.GetCamera())
        if main.keyboard.Pressed(hg.K_F2):
            self.view = (self.view + 1) % len(VIEWS)
            for control in self.controls:
                control.set_track_view(VIEWS[self.view])
        for control, camera, _ in zip(self.controls, self.cameras, self.aircraft):
            control.update(camera, dts)
        self.ready = True

    def start(self, model):
        """Points the cameras at the aircraft, with the lens of the normal camera."""
        for control, camera, aircraft in zip(self.controls, self.cameras, self.aircraft):
            lens = camera.GetCamera()
            lens.SetFov(model.GetFov())
            lens.SetZNear(model.GetZNear())
            lens.SetZFar(model.GetZFar())
            control.set_camera_tracking_target_distance(aircraft.camera_track_distance)
            control.set_track_view(VIEWS[self.view])
            control.setup(SmartCamera.TYPE_TRACKING, camera, aircraft.get_parent_node())

    def render(self, main):
        """Draws the frame in place of Main.render_frame. Returns the last view id."""
        self.ready = False
        views = hg.SceneForwardPipelinePassViewId()
        scene, width, height = main.scene, int(self.size.x), int(self.size.y)
        # The sky and sea are drawn first and must stay
        scene.canvas.clear_z = scene.canvas.clear_color = False
        vid, _ = hg.PrepareSceneForwardPipelineCommonRenderData(0, scene, main.render_data, main.pipeline,
                                                                main.pl_resources, views)
        for camera, buffer, _ in zip(self.cameras, self.buffers, self.aircraft):
            vid = main.sea_render.render(vid, camera, self.size, frame_buffer=buffer)
            lens = camera.GetCamera()
            state = hg.ComputePerspectiveViewState(camera.GetTransform().GetWorld(), lens.GetFov(), lens.GetZNear(),
                                                   lens.GetZFar(), hg.ComputeAspectRatioX(width, height))
            vid, _ = hg.PrepareSceneForwardPipelineViewDependentRenderData(
                vid, state, scene, main.render_data, main.pipeline, main.pl_resources, views)
            vid, _ = hg.SubmitSceneToForwardPipeline(vid, scene, hg.IntRect(0, 0, width, height), state, main.pipeline,
                                                     main.render_data, main.pl_resources, buffer.handle)
        scene.canvas.clear_z = scene.canvas.clear_color = True
        if vid > WINDOW_VIEW:
            raise RuntimeError("The split view needs %d drawing passes" % vid)
        self.compose(main, WINDOW_VIEW)
        self.passes = vid
        return vid

    def release(self):
        """Before a normal frame. The engine remembers which passes clear the picture,
        and Main.render_frame does not set that for all of its own."""
        for vid in range(self.passes):
            hg.SetViewClear(vid, hg.CF_None, 0x0, 1.0, 0)
        self.passes = 0

    def compose(self, main, vid):
        """The four pictures and their titles in the window."""
        post, window = main.post_process, hg.Vec2(self.width, self.height)
        hg.SetViewMode(vid, hg.VM_Sequential)  # texts over the pictures
        hg.SetViewFrameBuffer(vid, hg.InvalidFrameBufferHandle)
        hg.SetViewRect(vid, 0, 0, self.width, self.height)
        hg.SetViewClear(vid, hg.CF_Color | hg.CF_Depth, 0x0, 1.0, 0)
        Sprite.setup_matrix_sprites2D(vid, window)
        for i, (buffer, aircraft) in enumerate(zip(self.buffers, self.aircraft)):
            x, y = corner(i, self.width, self.height)
            matrix = hg.TransformationMat4(hg.Vec3(x + self.size.x / 2, y + self.size.y / 2, 1),
                                           hg.Vec3(hg.Deg(90), 0, 0),
                                           hg.Vec3(self.size.x - GAP, 1, self.size.y - GAP))
            textures = hg.UniformSetTextureList()
            textures.push_back(hg.MakeUniformSetTexture("s_tex", hg.GetColorTexture(buffer), 0))
            hg.DrawModel(vid, post.quad_model, post.post_process_program, post.quad_uniform_set_value_list, textures,
                         matrix, post.quad_render_state)
            self.write(main, vid, title(aircraft, self.target), x + 16, y + self.size.y - 30, 0.02, COLORS[i])
        if main.flag_display_HUD:
            self.write(main, vid, "F2: view   F4: one aircraft   F10: hide this line   Esc: quit", 16, 20, 0.013,
                       (1, 1, 1))

    def write(self, main, vid, text, x, y, size, color):
        """Text with a dark edge, to be read against sky and land. x and y in pixels from the lower left."""
        window = hg.Vec2(self.width, self.height)
        for shift, shade in ((1.5, hg.Color(0, 0, 0, 0.8)), (0, hg.Color(*color, 1))):
            Overlays.display_text2D(vid, window, text, hg.Vec2((x + shift) / self.width, (y - shift) / self.height),
                                    size, main.hud_font, shade, hg.DTHA_Left)
