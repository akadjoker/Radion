class BreakableBox(ScriptComponent):
    # Metres per second the hit has to carry before the box gives way, and
    # how hard the pieces are thrown apart once it does.
    min_speed = 2.0
    shard_speed = 6.0

    def on_start(self):
        print("BreakableBox on_start")
        self.fracture = self.node.get_component(Fracture)
        self.body = self.node.get_component(RigidBody)
        
        if self.fracture == None:
            print("  no Fracture component on this object")
        if self.body == None:
            print("  no RigidBody component on this object")

    def on_collision(self, other, began):
        print("BreakableBox on_collision")

        if self.fracture == None:
            print("  no Fracture, nothing to break")
            return
        if self.fracture.is_broken():
            print("  already broken")
            return
        if other == None or other.is_disposed():
            print("  other is gone")
            return

        # Not every hit comes from a body the script can read: a ragdoll's
        # limbs report the character, whose own object carries no RigidBody.
        # A hit that cannot be measured still counts as a hit.
        speed = self.min_speed
        other_body = other.get_component(RigidBody)
        if other_body != None:
            velocity = other_body.get_velocity()
            speed = velocity.length()
            if self.body != None:
                own = self.body.get_velocity()
                relative = Vec3(velocity.x - own.x, velocity.y - own.y, velocity.z - own.z)
                speed = relative.length()

        print("  hit by")
        print(other.get_name())
        print("  speed")
        print(speed)
        if speed < self.min_speed:
            print("  too slow, not breaking")
            return

        print("  BREAKING")
        self.fracture.break_at(other.get_global_position(), self.shard_speed)
