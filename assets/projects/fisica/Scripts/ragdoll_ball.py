class RagdollBallDemo(ScriptComponent):
    # All public values appear in the Zen Behaviour inspector and can be
    # tuned without editing this file.
    ball_name = "Sphere"
    walk_clip = "funnyGuy"
    walk_speed = 0.85
    contact_distance = 0.72
    explosion_radius = 4.0
    explosion_strength = 32.0
    blend_time = 0.15

    def on_start(self):
        self.animator = self.node.get_component<Animator>()
        self.ragdoll = self.node.get_component<Ragdoll>()
        self.ball = self.scene.find(self.ball_name)
        self._triggered = False

        if self.animator != None:
            self.animator.play(self.walk_clip, PLAY_LOOP, self.blend_time)

    def _explode(self, centre):
        if self._triggered:
            return

        # Activate first: Ragdoll.activate() adds all ten bodies to Scene
        # immediately, so the radial impulse below reaches them this frame.
        if self.ragdoll == None or not self.ragdoll.activate():
            return

        self._triggered = True
        self.scene.apply_radial_impulse(centre, self.explosion_radius,
                                        self.explosion_strength)

    def on_update(self, dt):
        if self._triggered or self.ball == None or self.ball.is_disposed():
            return

        position = self.node.get_global_position()
        ball_position = self.ball.get_global_position()
        # Walk only on the ground plane; the sphere's authored Y does not
        # pull the character down into the floor.
        delta = Vec3(ball_position.x - position.x, 0.0,
                     ball_position.z - position.z)
        distance = delta.length()

        if distance <= self.contact_distance:
            self._explode(ball_position)
            return

        #self.node.look_at(Vec3(ball_position.x, position.y, ball_position.z),
        #                  Vec3(0.0, 1.0, 0.0))

        step = self.walk_speed * dt
        remaining = distance - self.contact_distance
        if step > remaining:
            step = remaining
        if distance > 0.0001:
            self.node.set_global_position(position + delta * (step / distance))

        # Fire on the exact frame the movement reaches the contact radius,
        # instead of waiting for floating-point drift on the next frame.
        if remaining <= step + 0.0001:
            self._explode(ball_position)
