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
    assert(!RFPM_FeatureConfig::is_auth_configured(d));
    assert((d.flags & RFPM_FeatureConfig::FEAT_PWD_CHANGED) == 0);
    assert((d.flags & RFPM_FeatureConfig::FEAT_OTRSP_NET_ENABLE) != 0);
    assert((d.flags & RFPM_FeatureConfig::FEAT_BCD_PRIORITY) != 0);
    assert(d.otrsp_port == 12060 && d.rotctld_port == 4533 && d.tci_port == 50001);

    // Reject invalid user or weak password
    const uint8_t salt[RFPM_FeatureConfig::SALT_LEN] = {
        1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16
    };
    assert(!RFPM_FeatureConfig::set_credentials(d, "", "shack2026", salt));
    assert(!RFPM_FeatureConfig::set_credentials(d, "bad:user", "shack2026", salt));
    assert(!RFPM_FeatureConfig::set_credentials(d, "admin", "12345", salt));
    assert(RFPM_FeatureConfig::apply_set_auth_command(
        "RFPM_FEATURES_V1,SET_AUTH,user=k7mdl,pass=shack2026", d, salt));
    assert(RFPM_FeatureConfig::is_auth_configured(d));
    assert((d.flags & RFPM_FeatureConfig::FEAT_PWD_CHANGED) != 0);
    // "k7mdl:shack2026" -> base64 "azdtZGw6c2hhY2syMDI2"
    assert(RFPM_FeatureConfig::verify_basic_auth(d, "Basic azdtZGw6c2hhY2syMDI2"));
    // "k7mdl:wrongpass" -> base64 "azdtZGw6d3JvbmdwYXNz"
    assert(!RFPM_FeatureConfig::verify_basic_auth(d, "Basic azdtZGw6d3JvbmdwYXNz"));

    // SET preserves FEAT_PWD_CHANGED
    assert(RFPM_FeatureConfig::apply_set_command(
        "RFPM_FEATURES_V1,SET,flags=0005,otrsp=12061,rotctld=4534,tci=50002", d));
    assert((d.flags & RFPM_FeatureConfig::FEAT_PWD_CHANGED) != 0);
    assert((d.flags & RFPM_FeatureConfig::FEAT_TCI_ENABLE) != 0);
    assert(d.otrsp_port == 12061 && d.rotctld_port == 4534 && d.tci_port == 50002);

    RFPM_FeatureConfig::save(d, [&](size_t a, uint8_t v) { eeprom[a] = v; });
    RFPM_FeatureConfig::Data reloaded;
    RFPM_FeatureConfig::load(reloaded, false, [&](size_t a) { return eeprom[a]; });
    assert(RFPM_FeatureConfig::is_auth_configured(reloaded));
    assert(strcmp(reloaded.web_user, "k7mdl") == 0);
    assert(RFPM_FeatureConfig::verify_basic_auth(reloaded, "Basic azdtZGw6c2hhY2syMDI2"));
    assert(reloaded.otrsp_port == 12061);

    RFPM_FeatureConfig::clear_credentials(reloaded);
    assert(!RFPM_FeatureConfig::is_auth_configured(reloaded));
    assert(!RFPM_FeatureConfig::verify_basic_auth(reloaded, "Basic azdtZGw6c2hhY2syMDI2"));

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
