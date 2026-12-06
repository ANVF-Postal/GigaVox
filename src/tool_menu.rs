//! Pointer-mode controls for the native sandbox viewer.
use winit::keyboard::KeyCode;

#[derive(Default, PartialEq, Eq)]
pub enum Tool {
    #[default]
    Chisel,
    Spray,
}
#[derive(Default)]
pub struct Menu {
    pub tool: Tool,
    pub particles: bool,
    pub spring: bool,
    page: usize,
}
pub enum Action {
    Key(KeyCode),
    Capture,
    Save,
    Quit,
    Clear,
}
impl Menu {
    pub fn draw(
        &mut self,
        ctx: &egui::Context,
        captured: bool,
        materials: &gigavox::material::MaterialRegistry,
        material: &mut u16,
        brush: &mut u32,
        litres: f32,
        ms: f32,
    ) -> Option<Action> {
        let mut action = None;
        egui::Window::new("Ravine tools")
            .anchor(egui::Align2::RIGHT_BOTTOM, [-12., -12.])
            .resizable(false)
            .collapsible(false)
            .title_bar(!captured)
            .show(ctx, |ui| {
                if captured {
                    ui.label("Esc   •   Tools");
                    return;
                }
                ui.horizontal(|ui| {
                    for (i, title) in ["Tools", "Water", "Commands"].iter().enumerate() {
                        ui.selectable_value(&mut self.page, i, *title);
                    }
                });
                ui.separator();
                match self.page {
                    0 => {
                        ui.horizontal(|ui| {
                            ui.selectable_value(&mut self.tool, Tool::Chisel, "Chisel");
                            if ui
                                .selectable_value(&mut self.tool, Tool::Spray, "Spray water")
                                .clicked()
                            {
                                self.particles = true;
                            }
                        });
                        if self.tool == Tool::Chisel {
                            egui::ComboBox::from_label("Material")
                                .selected_text(
                                    materials.get(*material).map_or("Unknown", |d| &d.name),
                                )
                                .show_ui(ui, |ui| {
                                    for (id, definition) in materials.iter() {
                                        ui.selectable_value(material, id, &definition.name);
                                    }
                                });
                            ui.add(
                                egui::Slider::new(brush, 0..=gigavox::ROOT_LEVEL)
                                    .text("Brush")
                                    .custom_formatter(|n, _| {
                                        format!("{} cm", 6.25 * (1u32 << (n as u32)) as f32)
                                    }),
                            );
                            ui.label("Left click carves   ·   Right click places");
                        } else {
                            ui.label("Hold left mouse to spray toward the pointer.");
                        }
                    }
                    1 => {
                        ui.horizontal(|ui| {
                            ui.selectable_value(&mut self.particles, true, "MLS-MPM");
                            if ui
                                .selectable_value(&mut self.particles, false, "Grid brook")
                                .clicked()
                            {
                                self.tool = Tool::Chisel;
                            }
                        });
                        if self.particles {
                            ui.checkbox(&mut self.spring, "Spring source");
                            ui.label(format!(
                                "{litres:.1} / {:.0} L    {ms:.2} ms / physics step",
                                gigavox::fluid::CAPACITY_LITRES
                            ));
                            if litres >= gigavox::fluid::CAPACITY_LITRES {
                                ui.label("Particle budget reached");
                            }
                            if ui.button("Clear particle water").clicked() {
                                action = Some(Action::Clear);
                            }
                        }
                    }
                    _ => {
                        egui::Grid::new("commands").num_columns(2).show(ui, |ui| {
                            for (i, (name, key)) in [
                                ("Visit spring", KeyCode::KeyI),
                                ("Visit pine", KeyCode::KeyT),
                                ("Visit clearing", KeyCode::F1),
                                ("Walk / fly", KeyCode::KeyP),
                                ("Rotate sun", KeyCode::KeyK),
                                ("Sun height", KeyCode::KeyL),
                                ("Shadow range", KeyCode::KeyH),
                                ("Ambient occlusion", KeyCode::KeyJ),
                                ("Terrain LOD", KeyCode::F12),
                                ("VSync", KeyCode::F2),
                                ("Traversal mode", KeyCode::F3),
                                ("Streaming", KeyCode::F4),
                                ("Shorter view", KeyCode::F5),
                                ("Longer view", KeyCode::F6),
                                ("Visit exhibit", KeyCode::F7),
                                ("Rotate exhibit", KeyCode::F8),
                                ("Show exhibits", KeyCode::F9),
                                ("Next exhibit", KeyCode::F10),
                                ("Object detail", KeyCode::F11),
                                ("Smaller snap", KeyCode::KeyC),
                                ("Larger snap", KeyCode::KeyV),
                                ("Brush alignment", KeyCode::KeyG),
                            ]
                            .into_iter()
                            .enumerate()
                            {
                                if ui.button(name).clicked() {
                                    action = Some(Action::Key(key));
                                }
                                if i % 2 == 1 {
                                    ui.end_row();
                                }
                            }
                        });
                        ui.horizontal(|ui| {
                            if ui.button("Save terrain").clicked() {
                                action = Some(Action::Save);
                            }
                            if ui.button("Quit").clicked() {
                                action = Some(Action::Quit);
                            }
                        });
                    }
                }
                ui.separator();
                if ui.button("Resume mouse look").clicked() {
                    action = Some(Action::Capture);
                }
            });
        action
    }
}
