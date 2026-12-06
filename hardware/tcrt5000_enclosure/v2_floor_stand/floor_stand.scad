// TCRT5000 floor stand for the V1 enclosure. Units: mm.
// Export base, mast, carriage and shoe individually. Assembly shows exported meshes.
$fn = 48;
part = "assembly";

sensor_height = 126;
depth_position = 38;
arm_position = 62;
show_target = true;

eps = 0.04;
mast_y = 24;
socket_floor = 6;
socket_top = 24;
mast_t = 10;
mast_w = 46;
mast_h = 210;
mast_slot = [46, 198];
socket_clearance = 0.35;
height_bolt_y = [-13, 13];
socket_bolt_z = 18;
m4_clearance = 4.6;
m3_clearance = 3.5;

carriage_back = 8;
deck_bottom = -25.5;
deck_top = -19.5;
deck_end = 50;
depth_slot = [16, 40];
depth_bolt_y = [-9.5, 9.5];
shoe_top = -13.5;
shoe_face = 14;
sensor_bolt_z = [-8, 8];
v1_face = 27.4;
optical_center = 28;
height_limits = [for (offset = mast_slot) socket_floor+offset];
depth_limits = [for (offset = depth_slot) mast_t+offset];

module rounded_rect(x0, x1, y0, y1, r) {
    hull() for (x = [x0+r, x1-r], y = [y0+r, y1-r])
        translate([x,y]) circle(r=r);
}

module rounded_block(x0, x1, y0, y1, z0, z1, r) {
    translate([0,0,z0]) linear_extrude(height=z1-z0)
        rounded_rect(x0,x1,y0,y1,r);
}

module along_x(start, length) {
    // 2D coordinates become Y/Z. Extrusion becomes X.
    translate([start,0,0]) rotate([90,0,90])
        linear_extrude(height=length) children();
}

module horizontal_bore(x0, x1, y, z, diameter) {
    // Teardrop top prints with two self-supporting 45-degree faces.
    r = diameter/2;
    along_x(x0,x1-x0) translate([y,z]) hull() {
        circle(r=r);
        translate([0,r*sqrt(2)-0.06]) circle(r=0.06,$fn=8);
    }
}

module side_ribs(y0, y1, section) {
    for (y = [y0,-y1]) translate([0,y+(y1-y0),0]) rotate([90,0,0])
        linear_extrude(height=y1-y0) polygon(section);
}

module base() {
    difference() {
        union() {
            rounded_block(-103,32,-55,55,0,12,8);
            rounded_block(-6,16,mast_y-27,mast_y+27,12-eps,socket_top,3);
        }
        // Rear pocket for a low ballast block. The footprint stays flat underneath.
        rounded_block(-92,-32,-40,42,5.5,12+eps,4);
        translate([-socket_clearance,mast_y-mast_w/2-socket_clearance,socket_floor])
            cube([mast_t+2*socket_clearance,mast_w+2*socket_clearance,socket_top-socket_floor+eps]);
        for (y = height_bolt_y)
            horizontal_bore(-6-eps,16+eps,mast_y+y,socket_bolt_z,m4_clearance);
        // Pass a small cable tie through the two slots and the underside recess.
        for (y = [-26,-14]) rounded_block(-24,-17,y-1.5,y+1.5,-eps,12+eps,0.9);
        rounded_block(-26,-15,-29,-11,-eps,2,1.5);
    }
}

module mast() {
    along_x(0,mast_t) difference() {
        rounded_rect(-mast_w/2,mast_w/2,0,mast_h,3);
        for (y = height_bolt_y) {
            translate([y,socket_bolt_z-socket_floor]) circle(d=m4_clearance);
            hull() for (z = mast_slot) translate([y,z]) circle(d=m4_clearance);
        }
    }
}

module carriage() {
    difference() {
        union() {
            rounded_block(0,deck_end,-23,23,deck_bottom,deck_top,2);
            rounded_block(0,carriage_back,-23,23,deck_top-eps,16,1.5);
            side_ribs(18.5,22.5,[[5,deck_top-eps],[25,deck_top-eps],[5,11]]);
        }
        for (y = height_bolt_y)
            horizontal_bore(-eps,carriage_back+eps,y,0,m4_clearance);
        for (y = depth_bolt_y) hull() for (x = depth_slot)
            translate([x,y,deck_bottom-eps]) cylinder(h=deck_top-deck_bottom+2*eps,d=m4_clearance);
    }
}

module shoe() {
    difference() {
        union() {
            rounded_block(-7,shoe_face,-17,17,deck_top,shoe_top,1.5);
            rounded_block(8,shoe_face,-17,17,shoe_top-eps,14,1.5);
            side_ribs(14,16.5,[[-5,shoe_top-eps],[11,shoe_top-eps],[11,9]]);
        }
        for (y = depth_bolt_y)
            translate([0,y,deck_top-eps]) cylinder(h=shoe_top-deck_top+2*eps,d=m4_clearance);
        for (z = sensor_bolt_z)
            horizontal_bore(8-eps,shoe_face+eps,0,z,m3_clearance);
    }
}

module mast_flat() {
    translate([mast_h,0,0]) rotate([0,-90,0]) mast();
}

module mounted_mast() {
    translate([0,mast_y,socket_floor]) children();
}

module mounted_carriage(z) {
    translate([mast_t,mast_y,z]) children();
}

module mounted_shoe(z, x) {
    translate([x,mast_y,z]) children();
}

module mounted_sensor(z, x, position) {
    // Optical face points +X. The old arm's adjustment is now lateral.
    multmatrix([[0,0,-1,x+shoe_face+v1_face],
                [1,0,0,mast_y-position],
                [0,-1,0,z],
                [0,0,0,1]]) children();
}

module v1_body() {
    translate([0,0,0.8]) import("../v1/STL/01_sensor_body.stl",convexity=8);
}

module v1_lid() {
    translate([0,0,23.4]) rotate([180,0,0]) import("../v1/STL/02_service_lid.stl",convexity=8);
}

module v1_arm() {
    translate([0,0,23.4]) import("../v1/STL/03_sliding_arm.stl",convexity=8);
}

module v1_components() {
    color("#1c212b") translate([optical_center-2.9,-5.1,0]) cube([5.8,10.2,11.3]);
    color("#2d8884") translate([0,-7.1,11.3]) cube([32,14.2,1.6]);
    color("#3779cc") translate([10,-4,12.9]) cube([9,8,6.6]);
    color("#eee9e4") translate([-11,-6.5,12.9]) cube([10.5,13,6]);
}

module v1_screw_heads() {
    for (x = [3,29], y = [-13.5,13.5])
        translate([x,y,v1_face]) cylinder(d=7,h=4);
}

module x_pin(x0, x1, y, z, diameter) {
    translate([x0,y,z]) rotate([0,90,0]) cylinder(h=x1-x0,d=diameter,$fn=36);
}

module bolt_across_x(x0,x1,y,z,d) {
    x_pin(x0,x1,y,z,d);
    x_pin(x0-1,x0,y,z,d*2.1);
    x_pin(x0-1-d*0.55,x0-1,y,z,d*1.8);
    translate([x1,y,z]) rotate([0,90,0]) cylinder(h=d*0.7,d=d*2,$fn=6);
}

module fasteners(z,x) {
    color("#d4d4dd") {
        for (offset = height_bolt_y) {
            bolt_across_x(-6,16,mast_y+offset,socket_bolt_z,4);
            bolt_across_x(0,mast_t+carriage_back,mast_y+offset,z,4);
        }
        for (offset = depth_bolt_y) {
            translate([x,mast_y+offset,z+deck_bottom-2.5]) cylinder(h=2.5,d=7.5);
            translate([x,mast_y+offset,z+deck_bottom]) cylinder(h=shoe_top-deck_bottom,d=4);
            translate([x,mast_y+offset,z+shoe_top]) cylinder(h=3.2,d=8,$fn=6);
        }
        for (offset = sensor_bolt_z)
            bolt_across_x(x+8,x+shoe_face+4,mast_y,z+offset,3);
    }
}

module target_sample(z,x,position) {
    // Illustrative sidewall segment. Its clearance is for this rendering only.
    edge = x+shoe_face+v1_face+3.5;
    y = mast_y-position+optical_center;
    color("#35303e") along_x(edge,6) translate([y,z]) intersection() {
        translate([10,233]) difference() {
            circle(r=246,$fn=160);
            circle(r=219,$fn=160);
        }
        translate([-27,-18]) square([100,44]);
    }
    color("#fff4d5") translate([edge-0.2,y-5,z-6]) cube([0.2,10,12]);
}

module assembly() {
    z = sensor_height;
    x = depth_position;
    color("#44365a") import("STL/01_ballast_base.stl",convexity=10);
    color("#79629c") mounted_mast()
        rotate([0,90,0]) translate([-mast_h,0,0]) import("STL/02_slotted_mast.stl",convexity=10);
    color("#62468a") mounted_carriage(z)
        translate([0,0,deck_bottom]) import("STL/03_height_carriage.stl",convexity=8);
    color("#b28ad4") mounted_shoe(z,x)
        translate([0,0,deck_top]) import("STL/04_sensor_slide.stl",convexity=8);
    mounted_sensor(z,x,arm_position) {
        color("#9969c0") v1_body();
        color("#cab1e0") v1_lid();
        color("#8866ad") v1_arm();
        color("#d4d4dd") v1_screw_heads();
        v1_components();
    }
    fasteners(z,x);
    if (show_target) target_sample(z,x,arm_position);
}

// Shrink a small distance at intentional face contacts before testing for overlap.
module check_stand() {
    intersection() { base(); mounted_mast() translate([0,0,0.01]) mast(); }
    for (z = height_limits, x = depth_limits) {
        intersection() { base(); mounted_carriage(z) carriage(); }
        intersection() { base(); mounted_shoe(z,x) shoe(); }
        intersection() { mounted_mast() mast(); mounted_shoe(z,x) shoe(); }
        intersection() { mounted_mast() mast(); mounted_carriage(z) translate([0.01,0,0]) carriage(); }
        intersection() { mounted_carriage(z) carriage(); mounted_shoe(z,x) translate([0,0,0.01]) shoe(); }
    }
}

module check_sensor() {
    // Use the real V1 STL pieces and a clearance envelope for the cover screw heads.
    // Check the rear-most depth position and both ends plus centre of lateral travel.
    z = 126;
    x = mast_t+depth_slot[0];
    for (position = [52,62,72]) intersection() {
        union() {
            mounted_mast() mast();
            mounted_carriage(z) carriage();
            mounted_shoe(z,x) translate([-0.01,0,0]) shoe();
        }
        mounted_sensor(z,x,position) union() {
            v1_body();
            v1_lid();
            v1_arm();
            v1_screw_heads();
        }
    }
}

module check_fasteners() {
    intersection() {
        union() { base(); mounted_mast() mast(); }
        for (y = height_bolt_y) {
            x_pin(-8,18,mast_y+y,socket_bolt_z,4.04);
            x_pin(-7.2,-6.01,mast_y+y,socket_bolt_z,9);
            x_pin(16.01,17.2,mast_y+y,socket_bolt_z,9);
        }
    }
    for (z = height_limits) intersection() {
        union() { mounted_mast() mast(); mounted_carriage(z) carriage(); }
        for (y = height_bolt_y) x_pin(-2,20,mast_y+y,z,4.04);
    }
    for (z = height_limits, x = depth_limits) {
        intersection() {
            union() { mounted_carriage(z) carriage(); mounted_shoe(z,x) shoe(); }
            for (y = depth_bolt_y)
                translate([x,mast_y+y,z+deck_bottom-2]) cylinder(h=20,d=4.04,$fn=36);
        }
    }
    for (x = depth_limits, position = [52,72]) intersection() {
        union() { mounted_shoe(126,x) shoe(); mounted_sensor(126,x,position) v1_arm(); }
        for (offset = sensor_bolt_z) x_pin(x+6,x+shoe_face+6,mast_y,126+offset,3.04);
    }
}

module check_optical_keepout() {
    // The lens is nearest the stationary parts at minimum depth. Sliding the arm
    // laterally changes Y only. All head pieces follow the lens as depth changes.
    x = depth_limits[0];
    z = height_limits[0];
    intersection() {
        union() {
            base();
            mounted_mast() mast();
            mounted_carriage(z) carriage();
            mounted_shoe(z,x) shoe();
            mounted_sensor(z,x,52) union() {
                v1_body();
                v1_lid();
                v1_arm();
            }
        }
        translate([x+shoe_face+v1_face,-100,0]) cube([100,200,260]);
    }
}

if (part=="base") base();
else if (part=="mast") mast_flat();
else if (part=="carriage") translate([0,0,-deck_bottom]) carriage();
else if (part=="shoe") translate([0,0,-deck_top]) shoe();
else if (part=="assembly") assembly();
else if (part=="check_stand") check_stand();
else if (part=="check_sensor") check_sensor();
else if (part=="check_fasteners") check_fasteners();
else if (part=="check_optical_keepout") check_optical_keepout();
else assert(false,"Unknown part");
