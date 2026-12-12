outer = 20;
bore = 6;
height = 5;
$fn = 48;

difference() {
    cylinder(d = outer, h = height);
    translate([0, 0, -1]) cylinder(d = bore, h = height + 2);
}
