#include <assert.h>
#include <stdio.h>
#include <string.h>

#include "RFPM_FeatureConfig.h"
#include "MeterOtrspNet.h"

namespace {
uint8_t g_aux1 = 0;
uint8_t g_aux2 = 0;

bool on_aux(uint8_t ch, uint8_t val) {
    if (ch == 1) { g_aux1 = val; return true; }
    if (ch == 2) { g_aux2 = val; return true; }
    return false;
}
uint8_t get_aux(uint8_t ch) {
    return (ch == 1) ? g_aux1 : (ch == 2) ? g_aux2 : 0;
}
}  // namespace

int main(void) {
    // 1. FeatureConfig defaults, save/load, password update, SET/GET
    uint8_t eeprom[4096];
    memset(eeprom, 0xFF, sizeof(eeprom));

    RFPM_FeatureConfig::Data d;
    RFPM_FeatureConfig::load(d, false, [&](size_t a) { return eeprom[a]; });
    assert(RFPM_FeatureConfig::is_valid(d));
    assert(strcmp(d.web_user, "admin") == 0);
    assert(strcmp(d.web_pass, "0000") == 0);
    assert((d.flags & RFPM_FeatureConfig::FEAT_PWD_CHANGED) == 0);
    assert((d.flags & RFPM_FeatureConfig::FEAT_OTRSP_NET_ENABLE) != 0);
    assert((d.flags & RFPM_FeatureConfig::FEAT_BCD_PRIORITY) != 0);
    assert(d.otrsp_port == 12060 && d.rotctld_port == 4533 && d.tci_port == 50001);

    // Reject weak, default, or >24-char password
    assert(!RFPM_FeatureConfig::update_password(d, "wrong", "secret"));
    assert(!RFPM_FeatureConfig::update_password(d, "0000", "0000"));
    assert(!RFPM_FeatureConfig::update_password(d, "0000", "abc"));
    assert(!RFPM_FeatureConfig::update_password(d, "0000", "1234567890123456789012345"));
    assert(RFPM_FeatureConfig::update_password(d, "0000", "QevBKqee52v:2S2"));
    assert(RFPM_FeatureConfig::update_password(d, "QevBKqee52v:2S2", "shack2026"));
    assert((d.flags & RFPM_FeatureConfig::FEAT_PWD_CHANGED) != 0);

    // SET preserves FEAT_PWD_CHANGED
    assert(RFPM_FeatureConfig::apply_set_command(
        "RFPM_FEATURES_V1,SET,flags=0005,otrsp=12061,rotctld=4534,tci=50002", d));
    assert((d.flags & RFPM_FeatureConfig::FEAT_PWD_CHANGED) != 0);
    assert((d.flags & RFPM_FeatureConfig::FEAT_TCI_ENABLE) != 0);
    assert(d.otrsp_port == 12061 && d.rotctld_port == 4534 && d.tci_port == 50002);

    RFPM_FeatureConfig::save(d, [&](size_t a, uint8_t v) { eeprom[a] = v; });
    RFPM_FeatureConfig::Data reloaded;
    RFPM_FeatureConfig::load(reloaded, false, [&](size_t a) { return eeprom[a]; });
    assert(strcmp(reloaded.web_pass, "shack2026") == 0);
    assert(reloaded.otrsp_port == 12061);

    // 2. MeterOtrspNet parser tests
    const MeterOtrspNet::Callbacks cb = {on_aux, get_aux};
    char out[64];
    assert(MeterOtrspNet::handle_command("?NAME", cb, out, sizeof(out)) > 0);
    assert(strcmp(out, "NAMEK7MDL-RFPM\r") == 0);

    assert(MeterOtrspNet::handle_command("AUX112", cb, out, sizeof(out)) == 0);
    assert(g_aux1 == 12);
    assert(MeterOtrspNet::handle_command("?AUX1", cb, out, sizeof(out)) > 0);
    assert(strcmp(out, "AUX112\r") == 0);

    assert(MeterOtrspNet::handle_command("AUX25", cb, out, sizeof(out)) == 0);
    assert(g_aux2 == 5);
    assert(MeterOtrspNet::handle_command("?AUX2", cb, out, sizeof(out)) > 0);
    assert(strcmp(out, "AUX25\r") == 0);

    printf("test_feature_otrsp: all assertions passed\n");
    return 0;
}
