const std = @import("std");
const rl = @import("raylib");

const Boid = struct {
    pos: rl.Vector2,
    vel: rl.Vector2,
};

const Flock = struct {
    boids: []Boid,
    allocator: std.mem.Allocator,

    const max_speed: f32 = 3.0;
    const max_force: f32 = 0.05;
    const perception_radius: f32 = 50.0;
    const separation_radius: f32 = 25.0;

    const alignment_weight: f32 = 1.0;
    const cohesion_weight: f32 = 1.0;
    const separation_weight: f32 = 1.5;

    pub fn init(allocator: std.mem.Allocator, count: usize, width: f32, height: f32) !Flock {
        const boids = try allocator.alloc(Boid, count);
        const ts = std.time.milliTimestamp();
        const seed: u64 = @intCast(ts);

        var prng = std.Random.DefaultPrng.init(seed);
        const rand = prng.random();

        for (boids) |*boid| {
            boid.pos = rl.Vector2{
                .x = rand.float(f32) * width,
                .y = rand.float(f32) * height,
            };
            const angle = rand.float(f32) * std.math.tau;
            const speed = 2.0;
            boid.vel = rl.Vector2{
                .x = @cos(angle) * speed,
                .y = @sin(angle) * speed,
            };
        }

        return Flock{
            .boids = boids,
            .allocator = allocator,
        };
    }

    pub fn deinit(self: *Flock) void {
        self.allocator.free(self.boids);
    }

    pub fn update(self: *Flock, width: f32, height: f32) void {
        for (self.boids, 0..) |*boid, i| {
            var avg_vel = rl.Vector2{ .x = 0, .y = 0 };
            var avg_pos = rl.Vector2{ .x = 0, .y = 0 };
            var separation_force = rl.Vector2{ .x = 0, .y = 0 };
            var neighbor_count: f32 = 0;
            var separation_count: f32 = 0;

            for (self.boids, 0..) |other, j| {
                if (i == j) continue;

                const dx = other.pos.x - boid.pos.x;
                const dy = other.pos.y - boid.pos.y;
                const dist_sq = dx * dx + dy * dy;
                const dist = @sqrt(dist_sq);

                if (dist < perception_radius) {
                    avg_vel.x += other.vel.x;
                    avg_vel.y += other.vel.y;
                    avg_pos.x += other.pos.x;
                    avg_pos.y += other.pos.y;
                    neighbor_count += 1;
                }

                if (dist < separation_radius and dist > 0.001) {
                    separation_force.x += (boid.pos.x - other.pos.x) / dist;
                    separation_force.y += (boid.pos.y - other.pos.y) / dist;
                    separation_count += 1;
                }
            }

            var accel = rl.Vector2{ .x = 0, .y = 0 };

            if (neighbor_count > 0) {
                avg_vel.x /= neighbor_count;
                avg_vel.y /= neighbor_count;
                accel.x += (avg_vel.x - boid.vel.x) * alignment_weight * 0.05;
                accel.y += (avg_vel.y - boid.vel.y) * alignment_weight * 0.05;
            }

            if (neighbor_count > 0) {
                avg_pos.x /= neighbor_count;
                avg_pos.y /= neighbor_count;
                const toward_x = avg_pos.x - boid.pos.x;
                const toward_y = avg_pos.y - boid.pos.y;
                accel.x += toward_x * cohesion_weight * 0.001;
                accel.y += toward_y * cohesion_weight * 0.001;
            }

            if (separation_count > 0) {
                separation_force.x /= separation_count;
                separation_force.y /= separation_count;
                accel.x += separation_force.x * separation_weight * 0.05;
                accel.y += separation_force.y * separation_weight * 0.05;
            }

            boid.vel.x += accel.x;
            boid.vel.y += accel.y;

            const speed = @sqrt(boid.vel.x * boid.vel.x + boid.vel.y * boid.vel.y);
            if (speed > max_speed) {
                boid.vel.x = (boid.vel.x / speed) * max_speed;
                boid.vel.y = (boid.vel.y / speed) * max_speed;
            }

            boid.pos.x += boid.vel.x;
            boid.pos.y += boid.vel.y;

            if (boid.pos.x < 0) boid.pos.x = width;
            if (boid.pos.x > width) boid.pos.x = 0;
            if (boid.pos.y < 0) boid.pos.y = height;
            if (boid.pos.y > height) boid.pos.y = 0;
        }
    }

    pub fn draw(self: *Flock) void {
        for (self.boids) |boid| {
            const angle = std.math.atan2(boid.vel.y, boid.vel.x);
            const size: f32 = 8.0;

            const p1 = rl.Vector2{
                .x = boid.pos.x + @cos(angle) * size,
                .y = boid.pos.y + @sin(angle) * size,
            };
            const p2 = rl.Vector2{
                .x = boid.pos.x + @cos(angle + 2.4) * size * 0.6,
                .y = boid.pos.y + @sin(angle + 2.4) * size * 0.6,
            };
            const p3 = rl.Vector2{
                .x = boid.pos.x + @cos(angle - 2.4) * size * 0.6,
                .y = boid.pos.y + @sin(angle - 2.4) * size * 0.6,
            };

            rl.drawTriangle(p1, p2, p3, rl.Color.dark_blue);
            rl.drawTriangleLines(p1, p2, p3, rl.Color.blue);
        }
    }
};

pub fn main() !void {
    const window_width: i32 = 1000;
    const window_height: i32 = 1000;

    rl.initWindow(window_width, window_height, "Boids Simulation");
    defer rl.closeWindow();
    rl.setTargetFPS(60);

    var gpa = std.heap.GeneralPurposeAllocator(.{}){};
    defer _ = gpa.deinit();
    const allocator = gpa.allocator();

    var flock = try Flock.init(allocator, 150, @floatFromInt(window_width), @floatFromInt(window_height));
    defer flock.deinit();

    while (!rl.windowShouldClose()) {
        flock.update(@floatFromInt(window_width), @floatFromInt(window_height));

        rl.beginDrawing();
        defer rl.endDrawing();

        rl.clearBackground(rl.Color.ray_white);
        flock.draw();

        rl.drawText("Boids Simulation", 10, 10, 20, rl.Color.dark_gray);
        rl.drawFPS(10, window_height - 30);
    }
}
