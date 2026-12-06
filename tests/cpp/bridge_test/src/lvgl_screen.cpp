// The LVGL stand-in: screen code (an auton selector, a logo) compiles and runs; nothing is drawn.
#include <cmath>
#include <vector>

#include "liblvgl/lvgl.h"
#include "liblvgl/widgets/image/lv_image.h"
#include "main.h"

LV_IMAGE_DECLARE(test_logo);  // defined in logo.c, as LVGL's image converter writes it

static int clicks = 0;
static void on_click(lv_event_t*) { clicks++; }

void lvgl_screen() {
	lv_obj_t* button = lv_button_create(lv_screen_active());
	lv_obj_set_pos(button, 10, 20);
	lv_obj_set_size(button, 110, 200);
	lv_obj_add_event_cb(button, on_click, LV_EVENT_CLICKED, nullptr);
	lv_obj_set_style_bg_color(button, lv_color_hex(0xFF0000), LV_PART_MAIN);
	lv_obj_t* label = lv_label_create(button);
	lv_label_set_text_fmt(label, "auton %d", 3);
	lv_obj_t* image = lv_image_create(lv_screen_active());
	lv_obj_align(image, LV_ALIGN_CENTER, 0, 0);
	lv_image_set_src(image, &test_logo);
	printf("label \"%s\" on screen %u size %d x %d clicks %d\n", lv_label_get_text(label),
	       (unsigned)lv_obj_get_child_count(lv_screen_active()), (int)lv_obj_get_width(button),
	       (int)lv_obj_get_height(button), clicks);
	printf("logo %ux%u format 0x%x\n", (unsigned)test_logo.header.w, (unsigned)test_logo.header.h,
	       (unsigned)test_logo.header.cf);
	lv_obj_delete(button);
	printf("after delete %u\n", (unsigned)lv_obj_get_child_count(lv_screen_active()));
	printf("sqrtf %.1f sinf %.1f\n", std::sqrtf(16.0f), std::sinf(0.0f));  // newlib's <cmath>

	// A path preview, as a selector draws one: a canvas over a field image, with lines, a
	// rounded dot, an arrow and a label, in the fonts PROS's liblvgl has
	lv_obj_t* box = lv_obj_create(nullptr);
	lv_obj_remove_style_all(box);
	lv_obj_t* field = lv_image_create(box);
	lv_image_set_inner_align(field, LV_IMAGE_ALIGN_STRETCH);
	lv_obj_t* canvas = lv_canvas_create(box);
	static std::vector<uint8_t> pixels(LV_CANVAS_BUF_SIZE(240, 240, 32, LV_DRAW_BUF_STRIDE_ALIGN));
	lv_canvas_set_buffer(canvas, pixels.data(), 240, 240, LV_COLOR_FORMAT_ARGB8888);
	lv_canvas_fill_bg(canvas, lv_color_hex(0x000000), LV_OPA_TRANSP);
	lv_layer_t layer;
	lv_canvas_init_layer(canvas, &layer);
	lv_draw_line_dsc_t line;
	lv_draw_line_dsc_init(&line);
	line.color = lv_color_hex(0x00FF00);
	line.width = 2;
	line.round_start = line.round_end = 1;
	lv_point_precise_t from, to;
	from.x = from.y = 10;
	to.x = to.y = static_cast<lv_value_precise_t>(200);
	line.p1 = from;
	line.p2 = to;
	lv_draw_line(&layer, &line);
	lv_draw_rect_dsc_t dot;
	lv_draw_rect_dsc_init(&dot);
	dot.bg_color = lv_color_hex(0xFF0000);
	dot.radius = 3;
	dot.border_width = 2;
	lv_area_t area;
	lv_area_set(&area, 198, 198, 202, 202);
	lv_draw_rect(&layer, &dot, &area);
	lv_draw_triangle_dsc_t arrow;
	lv_draw_triangle_dsc_init(&arrow);
	arrow.bg_color = lv_color_hex(0xFFFF00);
	arrow.p[0] = from;
	arrow.p[1] = to;
	arrow.p[2] = from;
	lv_draw_triangle(&layer, &arrow);
	lv_draw_arc_dsc_t arc;
	lv_draw_arc_dsc_init(&arc);
	arc.center.x = arc.center.y = 120;
	arc.radius = 20;
	arc.end_angle = 90;
	lv_draw_arc(&layer, &arc);
	lv_draw_label_dsc_t text;
	lv_draw_label_dsc_init(&text);
	text.text = "start";
	text.font = &lv_font_montserrat_12;
	lv_draw_label(&layer, &text, &area);
	lv_canvas_finish_layer(canvas, &layer);
	lv_canvas_set_px(canvas, 1, 1, lv_color_white(), LV_OPA_COVER);
	lv_obj_t* status = lv_label_create(lv_screen_active());
	lv_obj_set_style_text_font(status, &lv_font_montserrat_16, 0);
	lv_label_set_long_mode(status, LV_LABEL_LONG_WRAP);
	lv_obj_set_parent(box, lv_screen_active());  // onto the screen, behind what's there
	lv_obj_move_to_index(box, 0);
	printf("canvas %d x %d drew %u, box at %d of %u on screen, bytes %u, tick %u, default font %d\n",
	       (int)lv_obj_get_width(canvas), (int)lv_obj_get_height(canvas),
	       (unsigned)vexsim_lv_canvas_draw_count(canvas), lv_obj_get_child(lv_screen_active(), 0) == box ? 0 : -1,
	       (unsigned)lv_obj_get_child_count(lv_screen_active()), (unsigned)pixels.size(), (unsigned)lv_tick_get(),
	       LV_FONT_DEFAULT == &lv_font_montserrat_14);
	lv_canvas_fill_bg(canvas, lv_color_hex(0x000000), LV_OPA_TRANSP);
	printf("after a fill %u\n", (unsigned)vexsim_lv_canvas_draw_count(canvas));
}
