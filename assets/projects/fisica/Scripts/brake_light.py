class BrakeLight(ScriptComponent):
    tail_light_material = "GDLM7_rueckleuch"

    def on_start(self):
        print("BrakeLight on_start")
        self.renderer = self.node.get_component(MeshRenderer)
        self.material = None

        if self.renderer == None:
            print("  no MeshRenderer on this object")
            return

        slot = self.renderer.find_material(self.tail_light_material)
        if slot < 0:
            print("  material not found")
            print(self.tail_light_material)
            return

        self.material = self.renderer.get_material(slot)

    def on_update(self, dt):
        if self.material == None:
            return

        braking = key_down(KEY_SPACE) or key_down(KEY_S) or key_down(KEY_DOWN)
        if braking:
            self.material.set_emissive(1.0, 0.02, 0.02, 1.0)
        else:
            self.material.set_emissive(0.0, 0.0, 0.0, 0.0)
