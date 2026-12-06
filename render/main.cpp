// membrane-render: strike a circular FDTD membrane offline and write a WAV.
//
//   membrane-render --out drum.wav --radius 0.15 --speed 100 --t60 1.5
//                   --hf 0.002 --strike 0.4 0 --pickup 0.3 0.2 --seconds 3
//   membrane-render --out hit.wav --mallet 3 --mallet-mass 0.01 --mallet-k 1e8

#include "membrane/Drum.h"
#include "membrane/WavWriter.h"

#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <vector>

namespace {

void usage() {
    std::puts(
        "membrane-render [options]\n"
        "  --out FILE         output WAV (default membrane.wav)\n"
        "  --radius M         drum radius in metres (default 0.15)\n"
        "  --speed M/S        wave speed, higher = tighter, higher pitch (default 100)\n"
        "  --t60 S            decay time in seconds, 0 = no loss (default 1.5)\n"
        "  --hf M2/S          high-frequency damping sigma1 (default 0.001)\n"
        "  --strike X Y       strike position, units of radius (default 0.4 0)\n"
        "  --width M          strike width, or mallet contact width, in metres\n"
        "                     (default 0.02, or 0.015 with --mallet)\n"
        "  --mallet V         hit with a felt mallet at V m/s instead of a velocity bump\n"
        "  --mallet-mass KG   mallet mass (default 0.01)\n"
        "  --mallet-k K       felt stiffness, N/m^alpha (default 1e8)\n"
        "  --mallet-alpha A   felt exponent (default 2.5)\n"
        "  --density KG/M2    head surface density (default 0.26)\n"
        "  --stiffness K      bending stiffness kappa, m^2/s (default 0; a 0.19 mm Mylar head is about 0.1)\n"
        "  --stretch X        tension rises as the head bulges: X times a Mylar head's (default 0 = none)\n"
        "  --stretch-limit L  the most stretch can add to c^2, as a fraction (default 1: pitch up to x1.41)\n"
        "  --shell D          seal air under the head in a shell D metres deep (default 0 = open)\n"
        "  --port R           a port of radius R metres in the shell (default 0 = sealed)\n"
        "  --marble X Y       a marble resting on the head at X Y, units of radius\n"
        "  --marble-mass KG   its mass (default 0.005)\n"
        "  --tilt DEG DIR     tilt the drum DEG degrees, downhill towards DIR degrees (the marble rolls)\n"
        "  --actuator X Y     a voice coil on a spring against the head at X Y, units of radius\n"
        "  --act-drive N      drive it with a sine of N newtons peak (default 0: it only presses)\n"
        "  --act-sine HZ      the drive's frequency (default 100)\n"
        "  --act-preload M    how far its spring would push the tip into the head; negative = a gap (default 0.0005)\n"
        "  --act-resonance HZ the coil's resonance on its spring (default 100)\n"
        "  --bow X Y          a bow (a rosined string through the head) at X Y, units of radius\n"
        "  --bow-force N      how hard it presses, N (default 2)\n"
        "  --bow-speed V      how fast it moves, m/s (default 0.2)\n"
        "  --bow-rod KG       the rod it rubs, fixed to the head (default 0.005; 0 = bare head)\n"
        "  --bow-time S       bow for S seconds, then lift it (default: throughout)\n"
        "  --snares           snare wires across the head\n"
        "  --snare-press N    how hard all the wires press on the head (default 4)\n"
        "  --snare-strands N  how many wires (default 8)\n"
        "  --snare-width M    the band of wires, across (default 0.07)\n"
        "  --snare-tension N  each wire's tension (default 30)\n"
        "  --snare-angle DEG  which way the wires run (default 0, along x)\n"
        "  --snare-t60 S      how long the wires ring on their own (default 0.3)\n"
        "  --snare-k K        stiffness of each touch, N/m (default 1e5)\n"
        "  --body MATERIAL    a shell that rings: maple, birch, acrylic, brass or steel\n"
        "  --body-thickness M its wall thickness (default 0.006); its height is --shell, or 0.05\n"
        "  --body-mix G       how loud the shell is in the mix, 1 = 40 dB up (default 1)\n"
        "  --pickup X Y       pickup position, units of radius (default 0.3 0.2)\n"
        "  --seconds S        length (default 3)\n"
        "  --rate HZ          sample rate (default 48000)\n"
        "  --grid-scale G     >= 1, coarser grid for speed (default 1)");
}

} // namespace

int main(int argc, char** argv) {
    membrane::MembraneParams p;
    p.hfDamping = 0.001;
    std::string out = "membrane.wav";
    double sx = 0.4, sy = 0.0, px = 0.3, py = 0.2, width = -1.0, seconds = 3.0;
    double malletSpeed = 0.0; // 0 = velocity bump
    membrane::MalletParams mallet;
    double shell = 0.0, port = 0.0;
    bool marble = false;
    double marbleX = 0.0, marbleY = 0.0;
    membrane::MarbleParams ball;
    bool actuator = false;
    double actX = 0.0, actY = 0.0, actDrive = 0.0, actHz = 100.0;
    membrane::ActuatorParams coil;
    bool bowing = false;
    double bowX = 0.0, bowY = 0.0, bowForce = 2.0, bowSpeed = 0.2, bowTime = -1.0;
    membrane::BowParams bowParams;
    bool body = false;
    membrane::ShellMaterial material = membrane::ShellMaterial::Maple;
    double bodyThickness = 0.006, bodyMix = 1.0;
    bool snares = false;
    membrane::SnareParams wires;

    for (int a = 1; a < argc; ++a) {
        auto arg = [&](int ahead = 1) -> const char* {
            if (a + ahead >= argc) { usage(); std::exit(1); }
            return argv[a + ahead];
        };
        const std::string k = argv[a];
        if (k == "--out") { out = arg(); a += 1; }
        else if (k == "--radius") { p.radius = std::atof(arg()); a += 1; }
        else if (k == "--speed") { p.waveSpeed = std::atof(arg()); a += 1; }
        else if (k == "--t60") { p.t60 = std::atof(arg()); a += 1; }
        else if (k == "--hf") { p.hfDamping = std::atof(arg()); a += 1; }
        else if (k == "--strike") { sx = std::atof(arg(1)); sy = std::atof(arg(2)); a += 2; }
        else if (k == "--width") { width = std::atof(arg()); a += 1; }
        else if (k == "--pickup") { px = std::atof(arg(1)); py = std::atof(arg(2)); a += 2; }
        else if (k == "--mallet") { malletSpeed = std::atof(arg()); a += 1; }
        else if (k == "--mallet-mass") { mallet.mass = std::atof(arg()); a += 1; }
        else if (k == "--mallet-k") { mallet.stiffness = std::atof(arg()); a += 1; }
        else if (k == "--mallet-alpha") { mallet.exponent = std::atof(arg()); a += 1; }
        else if (k == "--stiffness") { p.bendingStiffness = std::atof(arg()); a += 1; }
        else if (k == "--stretch") { p.stretchModulus = std::atof(arg()) * membrane::kMylarStretchModulus; a += 1; }
        else if (k == "--stretch-limit") { p.stretchLimit = std::atof(arg()); a += 1; }
        else if (k == "--marble") { marble = true; marbleX = std::atof(arg(1)); marbleY = std::atof(arg(2)); a += 2; }
        else if (k == "--marble-mass") { ball.mass = std::atof(arg()); a += 1; }
        else if (k == "--tilt") {
            ball.tilt = std::atof(arg(1)) * 3.141592653589793 / 180.0;
            ball.tiltDirection = std::atof(arg(2)) * 3.141592653589793 / 180.0;
            a += 2;
        }
        else if (k == "--actuator") { actuator = true; actX = std::atof(arg(1)); actY = std::atof(arg(2)); a += 2; }
        else if (k == "--act-drive") { actDrive = std::atof(arg()); a += 1; }
        else if (k == "--act-sine") { actHz = std::atof(arg()); a += 1; }
        else if (k == "--act-preload") { coil.preload = std::atof(arg()); a += 1; }
        else if (k == "--act-resonance") { coil.resonance = std::atof(arg()); a += 1; }
        else if (k == "--bow") { bowing = true; bowX = std::atof(arg(1)); bowY = std::atof(arg(2)); a += 2; }
        else if (k == "--bow-force") { bowForce = std::atof(arg()); a += 1; }
        else if (k == "--bow-speed") { bowSpeed = std::atof(arg()); a += 1; }
        else if (k == "--bow-rod") { bowParams.rodMass = std::atof(arg()); a += 1; }
        else if (k == "--bow-time") { bowTime = std::atof(arg()); a += 1; }
        else if (k == "--body") {
            body = true;
            const std::string m = arg();
            material = m == "birch" ? membrane::ShellMaterial::Birch : m == "acrylic" ? membrane::ShellMaterial::Acrylic
                     : m == "brass" ? membrane::ShellMaterial::Brass : m == "steel" ? membrane::ShellMaterial::Steel
                                                                     : membrane::ShellMaterial::Maple;
            a += 1;
        }
        else if (k == "--body-thickness") { bodyThickness = std::atof(arg()); a += 1; }
        else if (k == "--body-mix") { bodyMix = std::atof(arg()); a += 1; }
        else if (k == "--snares") { snares = true; }
        else if (k == "--snare-press") { wires.press = std::atof(arg()); a += 1; }
        else if (k == "--snare-strands") { wires.strands = std::atoi(arg()); a += 1; }
        else if (k == "--snare-width") { wires.width = std::atof(arg()); a += 1; }
        else if (k == "--snare-tension") { wires.tension = std::atof(arg()); a += 1; }
        else if (k == "--snare-angle") { wires.angle = std::atof(arg()) * 3.141592653589793 / 180.0; a += 1; }
        else if (k == "--snare-t60") { wires.t60 = std::atof(arg()); a += 1; }
        else if (k == "--snare-k") { wires.stiffness = std::atof(arg()); a += 1; }
        else if (k == "--shell") { shell = std::atof(arg()); a += 1; }
        else if (k == "--port") { port = std::atof(arg()); a += 1; }
        else if (k == "--density") { p.density = std::atof(arg()); a += 1; }
        else if (k == "--seconds") { seconds = std::atof(arg()); a += 1; }
        else if (k == "--rate") { p.sampleRate = std::atof(arg()); a += 1; }
        else if (k == "--grid-scale") { p.gridScale = std::atof(arg()); a += 1; }
        else { usage(); return k == "--help" || k == "-h" ? 0 : 1; }
    }

    membrane::CircularMembrane<float> head(p);
    head.setPickup(px, py);
    membrane::Drum<float> drum(head);
    if (shell > 0.0) {
        membrane::CavityParams c;
        c.volume = 3.141592653589793 * p.radius * p.radius * shell;
        c.portRadius = port;
        drum.setCavity(c);
    }
    if (marble) drum.setMarble(marbleX, marbleY, ball);
    if (actuator) drum.setActuator(actX, actY, coil);
    if (bowing) drum.setBow(bowX, bowY, bowParams);
    if (snares) drum.setSnares(wires);
    if (body) {
        drum.setShell(membrane::shellOf(material, bodyThickness, shell > 0.0 ? shell : 0.05));
        drum.setShellMics(std::atan2(py, px), std::atan2(py, px));
    }
    if (malletSpeed > 0.0) {
        if (width > 0.0) mallet.width = width;
        drum.hitMallet(sx, sy, malletSpeed, mallet);
    } else {
        head.strike(sx, sy, width > 0.0 ? width : 0.02);
    }

    const auto frames = static_cast<std::size_t>(seconds * p.sampleRate);
    std::vector<float> audio(frames);

    const auto t0 = std::chrono::steady_clock::now();
    const double w = 2.0 * 3.141592653589793 * actHz / p.sampleRate;
    for (std::size_t n = 0; n < frames; ++n) {
        if (actuator && actDrive > 0.0) drum.drive(actDrive * std::sin(w * double(n)));
        if (bowing) { // pressed on over 20 ms, lifted at --bow-time
            const double t = double(n) / p.sampleRate;
            const double on = bowTime < 0.0 || t < bowTime ? std::min(1.0, t / 0.02) : 0.0;
            drum.bow(bowForce * on, bowSpeed);
        }
        audio[n] = drum.step();
        if (body) audio[n] += static_cast<float>(100.0 * bodyMix * drum.shell().left());
    }
    const auto t1 = std::chrono::steady_clock::now();
    const double elapsed = std::chrono::duration<double>(t1 - t0).count();

    // Only points inside the drum are updated, so count those.
    const double updates = double(head.interiorPoints()) * double(frames);
    std::printf("grid %zu x %zu, %zu points inside the drum, h = %.2f mm, Courant %.4f\n",
                head.gridSize(), head.gridSize(), head.interiorPoints(), head.gridSpacing() * 1000.0,
                head.courant());
    if (snares) std::printf("snares: %d touch points\n", drum.snares().touches());
    if (body) {
        std::printf("shell: %.2f kg, modes", drum.shell().mass());
        for (int n = 2; n <= 6; ++n) std::printf(" %.0f/%.0f", drum.shell().frequency(n, 0), drum.shell().frequency(n, 1));
        std::printf(" Hz ...\n");
    }
    std::printf("ideal fundamental %.1f Hz\n", membrane::idealFundamental(p.radius, p.waveSpeed));
    std::printf("rendered %.2f s of audio in %.3f s (%.1fx real time, %.2f ns per point per sample)\n",
                seconds, elapsed, seconds / elapsed, elapsed * 1e9 / updates);

    if (!membrane::writeWav24(out, audio, static_cast<int>(p.sampleRate))) {
        std::fprintf(stderr, "could not write %s\n", out.c_str());
        return 1;
    }
    std::printf("wrote %s\n", out.c_str());
    return 0;
}
