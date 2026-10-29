//#include "aicwf_ch_follow.h"
#include "rwnx_msg_tx.h"

#define BCN_INTERVAL 100
#define CSA_COUNT 10

int rwnx_cfg80211_channel_switch(struct wiphy *wiphy,
                                 struct net_device *dev,
                                 struct cfg80211_csa_settings *params);


static u8 *aicwf_find_ie(u8 eid, u8 *ies, int len){
    u8 *pos = NULL;
    u8 *ret_pos = NULL;
    int index = 0;
    int offset = 0;

    pos = ies;
    AICWFDBG(LOGDEBUG, "%s to find eid:%d \r\n", __func__, eid);

    do{
        AICWFDBG(LOGTRACE, "%s index:%d eid:%d \r\n", __func__, index, pos[index]);
        if(pos[index] == eid){
            AICWFDBG(LOGTRACE, "%s find eid:%d\r\n", __func__, eid);
            ret_pos = &pos[index];
            break;
        }
        
        //AICWFDBG(LOGTRACE, "%s len:%d \r\n", __func__, pos[index + 1]);
        offset = pos[index + 1] + 2;
        //AICWFDBG(LOGTRACE, "%s offset:%d \r\n", __func__, offset);

        index += offset;

        if(index > len){
            ret_pos = NULL;
            break;
        }
    }while(1);


    return ret_pos;
}


static void aicwf_ie_insert(u8 *buf, int buf_len, int insert_ofst, u8* insert_ie, int insert_ie_len){

    u8 *buf_tmp = NULL;
    int ofst_len = 0;

    buf_tmp = (u8*)vmalloc(sizeof(u8) * buf_len);
    memset(buf_tmp, 0, buf_len);

    memcpy(buf_tmp, buf, insert_ofst);
    ofst_len = insert_ofst;
    
    memcpy((buf_tmp + ofst_len), insert_ie, insert_ie_len);
    ofst_len += insert_ie_len;
    
    memcpy((buf_tmp + ofst_len), (buf + insert_ofst), buf_len - insert_ofst - insert_ie_len);

    memcpy(buf, buf_tmp, buf_len);
    vfree(buf_tmp);
    
}

static u8* aicwf_ie_remove(u8 *buf, int *buf_len, int eid){
    u8 *buf_tmp = NULL;
    int ofst_len = 0;
    u8 *ptr;
    int ret_len = 0;
    int eid_len = 0;
    int hand_len = 0;
    int tail_len = 0;
    int var_offset = offsetof(struct ieee80211_mgmt, u.beacon.variable);
    int bcn_len = 0;
    u8 *var_pos = NULL;

    bcn_len = (*buf_len) - var_offset;
    var_pos = buf + var_offset;


    buf_tmp = (u8*)vmalloc(sizeof(u8) * (*buf_len));
    memset(buf_tmp, 0, (*buf_len));
    ptr = aicwf_find_ie(eid, var_pos, bcn_len);
    if(!ptr){
        vfree(buf_tmp);//free tmp buf
        return buf;
    }
    
    eid_len = ptr[1] + 2;//include eid and len

    hand_len = ptr - buf;
    memcpy(buf_tmp, buf, hand_len);
    memcpy((buf_tmp + hand_len), (ptr + eid_len), ((*buf_len) - hand_len - eid_len));
    //rwnx_data_dump((char*)__func__, buf_tmp, ((*buf_len) - eid_len));

    vfree(buf);//free old buf
    *buf_len = (*buf_len) - eid_len;
    return buf_tmp;
}

static void aicwf_create_csa_bcn(struct rwnx_vif *rwnx_vif, u8* csa_ie,
                                            struct cfg80211_csa_settings *params){

    u8 *bcn = NULL;
    int bcn_total_len = 0;
    int var_offset = offsetof(struct ieee80211_mgmt, u.beacon.variable);
    u8 *var_pos  = NULL;
    int bcn_len = 0;
    u8 *tim_point = NULL;
    int tim_len = 0;
    int insert_ofst = 0;
    u8 *csa_point = NULL;
    u16 csa_len[BCN_MAX_CSA_CPT];
    
    AICWFDBG(LOGTRACE, "%s enter\r\n", __func__);

    bcn_total_len = rwnx_vif->ap.aicwf_ch_follow.bcn_len + sizeof(struct csa_ie);
    bcn = (u8*)vmalloc(sizeof(u8) * bcn_total_len);
    memset(bcn, 0, bcn_total_len);
    memcpy(bcn, rwnx_vif->ap.aicwf_ch_follow.bcn, bcn_total_len);
    
    //bcn_len and var_pos are starting from EID SSID
    bcn_len = bcn_total_len - var_offset;
    var_pos = bcn + var_offset;

    tim_point = aicwf_find_ie(WLAN_EID_TIM, var_pos, bcn_len);
    tim_len = tim_point[1] + 1;

    insert_ofst = (tim_point - bcn) + tim_len + 1;
    aicwf_ie_insert(bcn, bcn_total_len, insert_ofst, csa_ie, sizeof(struct csa_ie));
    AICWFDBG(LOGDEBUG, "%s insert_ofst:%d \r\n", __func__, insert_ofst);
    //rwnx_data_dump((char*)__func__, bcn, bcn_total_len);
    
    params->beacon_csa.head_len = tim_point - bcn;
    params->beacon_csa.tail_len = bcn_total_len - (tim_point - bcn) - tim_len - 1;

    //create head
    params->beacon_csa.head = (const u8*)vmalloc(sizeof(const u8) * params->beacon_csa.head_len);
    memcpy(params->beacon_csa.head, bcn, params->beacon_csa.head_len);
    //rwnx_data_dump((char*)__func__, params->beacon_csa.head, params->beacon_csa.head_len);

    //create tail
    params->beacon_csa.tail = (const u8*)vmalloc(sizeof(const u8) * params->beacon_csa.tail_len);
    memcpy(params->beacon_csa.tail, (bcn + params->beacon_csa.head_len + tim_len + 1), params->beacon_csa.tail_len); 
    //rwnx_data_dump((char*)__func__, params->beacon_csa.tail, params->beacon_csa.tail_len);

    csa_point = aicwf_find_ie(WLAN_EID_CHANNEL_SWITCH, var_pos, bcn_len);
    csa_len[0] = csa_point[1] + 1;// include len
    csa_len[1] = 0;

    params->counter_offsets_beacon = (const u16*)vmalloc(sizeof(const u16) * 2);
    memcpy(params->counter_offsets_beacon, &csa_len, sizeof(const u16) * 2);

    AICWFDBG(LOGDEBUG, "%s params->counter_offsets_beacon:%d \r\n", __func__, params->counter_offsets_beacon[0]);

}

static void aicwf_create_csa_after_bcn(struct rwnx_vif *rwnx_vif, 
                                            struct cfg80211_csa_settings *params){
    u8 *bcn = NULL;
    int bcn_total_len = 0;
    int var_offset = offsetof(struct ieee80211_mgmt, u.beacon.variable);
    u8 *var_pos  = NULL;
    int bcn_len = 0;
    u8 *tim_point = NULL;
    int tim_len = 0;
    int insert_ofst = 0;
    u8 *ds_set_pot = NULL;
    u8 *ht_op_info_pot = NULL;
    u8 *vht_op_pot = NULL;
    u8 *support_rate_pot = NULL;
    
    AICWFDBG(LOGTRACE, "%s enter\r\n", __func__);

    bcn_total_len = rwnx_vif->ap.aicwf_ch_follow.bcn_len;
    bcn = (u8*)vmalloc(sizeof(u8) * bcn_total_len);
    memset(bcn, 0, bcn_total_len);
    memcpy(bcn, rwnx_vif->ap.aicwf_ch_follow.bcn, bcn_total_len);

    if(params->chandef.chan->band == NL80211_BAND_5GHZ){
        bcn = aicwf_ie_remove(bcn, &bcn_total_len, WLAN_EID_ERP_INFO);
        bcn = aicwf_ie_remove(bcn, &bcn_total_len, WLAN_EID_EXT_SUPP_RATES);
    }

    //bcn_len and var_pos are starting from EID SSID
    bcn_len = bcn_total_len - var_offset;
    var_pos = bcn + var_offset;

    if(params->chandef.chan->band == NL80211_BAND_5GHZ){
        support_rate_pot = aicwf_find_ie(WLAN_EID_SUPP_RATES, var_pos, bcn_len);
        support_rate_pot[2] = 0x8C;
        support_rate_pot[3] = 0x12;
        support_rate_pot[4] = 0x98;
        support_rate_pot[5] = 0x24;
        support_rate_pot[6] = 0xB0;
        support_rate_pot[7] = 0x48;
        support_rate_pot[8] = 0x60;
        support_rate_pot[9] = 0x6C;
    }

    //modify WLAN_EID_DS_PARAMS 
    ds_set_pot = aicwf_find_ie(WLAN_EID_DS_PARAMS, var_pos, bcn_len);
    if(ds_set_pot){
        AICWFDBG(LOGINFO, "%s %x %x %x \r\n", __func__, ds_set_pot[0], ds_set_pot[1], ds_set_pot[2]);
        ds_set_pot[2] = ieee80211_frequency_to_channel(params->chandef.chan->center_freq);
        AICWFDBG(LOGINFO, "%s DS:%d \r\n", __func__, ds_set_pot[2]);
    }

    //modify WLAN_EID_HT_OPERATION
    ht_op_info_pot = aicwf_find_ie(WLAN_EID_HT_OPERATION, var_pos, bcn_len);
    if(ht_op_info_pot){
        //set pri ch
        ht_op_info_pot[2] = ieee80211_frequency_to_channel(params->chandef.chan->center_freq);
        AICWFDBG(LOGINFO, "%s set pri ch:%d \r\n", __func__, ht_op_info_pot[2]);

        //check expand channel

        if(params->chandef.chan->band == NL80211_BAND_2GHZ){
            //check 2.4G
            if(rwnx_vif->ap.aicwf_ch_follow.freq_expand_flag == BELOW){
                //below
                ht_op_info_pot[3] = ht_op_info_pot[3] & 0xfc;
                ht_op_info_pot[3] = ht_op_info_pot[3] | 0x03;
            }else{
                //above
                ht_op_info_pot[3] = ht_op_info_pot[3] & 0xfc;
                ht_op_info_pot[3] = ht_op_info_pot[3] | 0x01;
            }
        }else if(params->chandef.chan->band == NL80211_BAND_5GHZ && 
                params->chandef.width >= NL80211_CHAN_WIDTH_40){
            //check 5G
            if(rwnx_vif->ap.aicwf_ch_follow.freq_expand_flag == BELOW){
                //below
                ht_op_info_pot[3] = ht_op_info_pot[3] & 0xfc;
                ht_op_info_pot[3] = ht_op_info_pot[3] | 0x03;
            }else{
                //above
                ht_op_info_pot[3] = ht_op_info_pot[3] & 0xfc;
                ht_op_info_pot[3] = ht_op_info_pot[3] | 0x01;
            }
        } 
        AICWFDBG(LOGDEBUG, "%s expand_ch_flag: %d", __func__, rwnx_vif->ap.aicwf_ch_follow.freq_expand_flag);
    }


    //modify WLAN_EID_VHT_OPERATION
    vht_op_pot = aicwf_find_ie(WLAN_EID_VHT_OPERATION, var_pos, bcn_len);

    switch(params->chandef.width){
        case NL80211_CHAN_WIDTH_20_NOHT:
            params->chandef.center_freq1 = params->chandef.chan->center_freq;
            if(vht_op_pot){
                vht_op_pot[2] = 0x00;
                vht_op_pot[3] = 0x00;
            }
            break;
        case NL80211_CHAN_WIDTH_20:
            params->chandef.center_freq1 = params->chandef.chan->center_freq;
            if(vht_op_pot){
                vht_op_pot[2] = 0x00;
                vht_op_pot[3] = 0x00;
            }
            break;
        case NL80211_CHAN_WIDTH_40://40M
            if(rwnx_vif->ap.aicwf_ch_follow.freq_expand_flag == ABOVE){
                params->chandef.center_freq1 = params->chandef.chan->center_freq + 10;
            }else{
                params->chandef.center_freq1 = params->chandef.chan->center_freq - 10;
            }
            
            if(vht_op_pot){
                vht_op_pot[2] = 0x00;
                vht_op_pot[3] = 0x00;
            }
            break;
        case NL80211_CHAN_WIDTH_80://80M

            if(vht_op_pot){
                vht_op_pot[2] = 0x01;
                
                if(rwnx_vif->ap.aicwf_ch_follow.freq_expand_flag == ABOVE){
                    //rwnx_ap_param->center_freq1 = rwnx_ap_param->mac_chan_def.freq + 30;
                    vht_op_pot[3] = ieee80211_frequency_to_channel(params->chandef.center_freq1);
                }else{
                    //rwnx_ap_param->center_freq1 = rwnx_ap_param->mac_chan_def.freq - 30;
                    vht_op_pot[3] = ieee80211_frequency_to_channel(params->chandef.center_freq1);
                }
                
                AICWFDBG(LOGINFO, "%s change to ch width 80M %d\r\n", __func__, vht_op_pot[3]);
            }
            break;
         default:
            break;
    }


    tim_point = aicwf_find_ie(WLAN_EID_TIM, var_pos, bcn_len);
    tim_len = tim_point[1] + 1;
 
    params->beacon_after.head_len = tim_point - bcn;
    params->beacon_after.tail_len = bcn_total_len - (tim_point - bcn) - tim_len - 1;

    //create head
    params->beacon_after.head = (const u8*)vmalloc(sizeof(const u8) * params->beacon_after.head_len);
    memcpy(params->beacon_after.head, bcn, params->beacon_after.head_len);

    //create tail
    params->beacon_after.tail = (const u8*)vmalloc(sizeof(const u8) * params->beacon_after.tail_len);
    memcpy(params->beacon_after.tail, (bcn + params->beacon_after.head_len + tim_len + 1), params->beacon_after.tail_len); 



}


int ch_5g_40m_list[] = {38, 46, 54, 62, 102, 110, 118, 126, 134, 142, 151, 159};
int ch_5g_80m_list[] = {42, 58, 106, 122, 138, 155};

static int aicwf_check_5g_expand(struct cfg80211_chan_def *chandef){
    int index = 0;
    int result = 0;
    int ch_width = 0;
    
    AICWFDBG(LOGTRACE, "%s enter width:%d\r\n", __func__, chandef->width);

    ch_width = chandef->width;
    
    if(ch_width == NL80211_CHAN_WIDTH_40){
        //40M
        for(index = 0;index < sizeof(ch_5g_40m_list); index++){
            result = ieee80211_frequency_to_channel(chandef->chan->center_freq) - ch_5g_40m_list[index];
            if(result == 2 || result == -2){
                break;
            }
        }
        if(result == 2){
            return BELOW;
        }else if(result == -2){
            return ABOVE;
        }else{
            AICWFDBG(LOGERROR, "%s check 5g expand error \r\n", __func__);
            return BELOW;
        }
    }else{
        //80M
        for(index = 0; index < sizeof(ch_5g_80m_list); index++){
            result = ieee80211_frequency_to_channel(chandef->chan->center_freq) - ch_5g_80m_list[index];
            if(result <= 6 && result >= -6){
                break;
            }
        }

        if(result > 0){
            chandef->center_freq1 = ieee80211_channel_to_frequency(ch_5g_80m_list[index], NL80211_BAND_5GHZ);
            return BELOW;
        }else if(result < 0){
            chandef->center_freq1 = ieee80211_channel_to_frequency(ch_5g_80m_list[index], NL80211_BAND_5GHZ);
            return ABOVE;
        }else{
            AICWFDBG(LOGERROR, "%s check 5g expand error \r\n", __func__);
            return BELOW;
        }
        
    }

    return BELOW;
}


static int aicwf_check_2_4g_expand(struct cfg80211_chan_def *chandef){
    int index = 0;
    int result = 0;
    int ch_width = 0;
    
    AICWFDBG(LOGTRACE, "%s enter\r\n", __func__);

    ch_width = chandef->width;

    if(chandef->width == NL80211_CHAN_WIDTH_40){
        if(chandef->chan->center_freq > 2452){
            chandef->center_freq1 = chandef->chan->center_freq - 10;
            return BELOW;
        }else{
            chandef->center_freq1 = chandef->chan->center_freq + 10;
            return ABOVE;
        }
    }else{
        chandef->center_freq1 = chandef->chan->center_freq;
    }
    return BELOW;
}

static void aicwf_ch_follow(struct rwnx_vif *rwnx_vif, 
                                            int freq, 
                                            struct cfg80211_chan_def *chandef){
    int width_max = chandef->width;
    struct wiphy *wiphy = NULL;
    
    AICWFDBG(LOGTRACE, "%s enter width_max:%d\r\n", __func__, width_max);

    wiphy = priv_to_wiphy(rwnx_vif->rwnx_hw);
    
   
//modify band
    if(freq <= 2484){
        AICWFDBG(LOGINFO, "%s change to 2.4G\r\n", __func__);
        //chandef->chan->band = NL80211_BAND_2GHZ;
        chandef->width = min(NL80211_CHAN_WIDTH_40, width_max);
    }else{
        AICWFDBG(LOGINFO, "%s change to 5G\r\n", __func__);
        //chandef->chan->band = NL80211_BAND_5GHZ;
        chandef->width = min(NL80211_CHAN_WIDTH_80, width_max);
    }

//set center_freq
    chandef->chan = ieee80211_get_channel(wiphy, freq);
    int index = 0;
    struct rwnx_vif *target_vif ;
    for(index = 0;index < (NX_VIRT_DEV_MAX + NX_REMOTE_STA_MAX); index++){
        target_vif = rwnx_vif->rwnx_hw->vif_table[index];
        if(target_vif && atomic_read(&target_vif->drv_conn_state) == RWNX_DRV_STATUS_CONNECTED){
            target_vif = rwnx_vif->rwnx_hw->vif_table[index];
            break;
        }
        target_vif = NULL;
    }

//set center_freq1 and expand flag
    if(chandef->chan->band == NL80211_BAND_2GHZ){
        //rwnx_vif->ap.aicwf_ch_follow.freq_expand_flag = aicwf_check_2_4g_expand(chandef);
        if(!target_vif)
			rwnx_vif->ap.aicwf_ch_follow.freq_expand_flag = aicwf_check_2_4g_expand(chandef);
		else{
			if(target_vif->sta.ap->center_freq1 > target_vif->sta.ap->center_freq){
				rwnx_vif->ap.aicwf_ch_follow.freq_expand_flag = 1;
				chandef->center_freq1 = chandef->chan->center_freq + 10;
			} else {
				rwnx_vif->ap.aicwf_ch_follow.freq_expand_flag = 0;
				chandef->center_freq1 = chandef->chan->center_freq - 10;
			}
		}
    }else{
        rwnx_vif->ap.aicwf_ch_follow.freq_expand_flag = aicwf_check_5g_expand(chandef);
    }

}

static void aicwf_create_chandef(struct rwnx_vif *rwnx_vif, 
                                            int freq, 
                                            struct cfg80211_chan_def *chandef){
    struct cfg80211_ap_settings *settings = NULL;

    AICWFDBG(LOGTRACE, "%s enter\r\n", __func__);

    settings = &rwnx_vif->ap.aicwf_ch_follow.settings;

    *chandef = settings->chandef;

    if(cfg80211_chandef_valid(chandef)){
        AICWFDBG(LOGINFO, "%s chandef valid\r\n", __func__);
    }else{
        AICWFDBG(LOGINFO, "%s chandef invalid\r\n", __func__);
    }
    
    aicwf_ch_follow(rwnx_vif, freq, chandef);
    
}


static void aicwf_set_csa_settings(struct rwnx_vif *rwnx_vif, 
                                            int freq, 
                                            struct cfg80211_csa_settings *csa_settings){

    int bcn_len = 0;
    char *bcn = NULL;
    u16 csa_oft[BCN_MAX_CSA_CPT];
    int bcn_total_len = 0;
    struct csa_ie csa_ie;
    struct csa_ie ex_csa_ie;

    AICWFDBG(LOGTRACE, "%s enter\r\n", __func__);

    //csa_oft to zero
    memset(csa_oft, 0, BCN_MAX_CSA_CPT);
    
    aicwf_create_chandef(rwnx_vif, freq, &csa_settings->chandef);
    
    csa_settings->count = CSA_COUNT;//csa count
    csa_settings->n_counter_offsets_beacon = 1;
    
    //set csa ie init
    csa_ie.eid = WLAN_EID_CHANNEL_SWITCH;
    csa_ie.len = 3;
    csa_ie.csm = 0;
    csa_ie.new_ch = ieee80211_frequency_to_channel(freq);
    csa_ie.ch_sw_c = csa_settings->count;

    aicwf_create_csa_bcn(rwnx_vif, (u8*)&csa_ie, csa_settings);
    aicwf_create_csa_after_bcn(rwnx_vif, csa_settings);

    

}

void aicwf_cfg80211_change_beacon_for_5g(struct rwnx_vif *vif, u8 *bcn, int bcn_len){
    
    int var_offset = offsetof(struct ieee80211_mgmt, u.beacon.variable);
    u8 *var_pos  = NULL;
    u8 *support_rate_pot = NULL;

    struct cfg80211_csa_settings *params;

    params = &vif->ap.aicwf_ch_follow.csa_settings;

    if(!vif->ap.aicwf_ch_follow.bcn || 
        vif->ap.aicwf_ch_follow.bcn_len == 0 ||
        !params->chandef.chan){
        AICWFDBG(LOGINFO, "%s not need to use this func \r\n", __func__);
        return;
    }
    
    //bcn_len and var_pos are starting from EID SSID
    bcn_len = bcn_len - var_offset;
    var_pos = bcn + var_offset;
    
    if(params->chandef.chan->band == NL80211_BAND_5GHZ){
        support_rate_pot = aicwf_find_ie(WLAN_EID_SUPP_RATES, var_pos, bcn_len);
        support_rate_pot[2] = 0x8C;
        support_rate_pot[3] = 0x12;
        support_rate_pot[4] = 0x98;
        support_rate_pot[5] = 0x24;
        support_rate_pot[6] = 0xB0;
        support_rate_pot[7] = 0x48;
        support_rate_pot[8] = 0x60;
        support_rate_pot[9] = 0x6C;
    }

}

int aicwf_cfg80211_change_beacon(struct wiphy *wiphy, struct net_device *dev,
                                       struct cfg80211_beacon_data *new_bcn)
{
    struct rwnx_hw *rwnx_hw = wiphy_priv(wiphy);
    struct rwnx_vif *vif = netdev_priv(dev);
    struct rwnx_bcn *bcn = &vif->ap.bcn;
    struct rwnx_ipc_elem_var elem;
    u8 *buf;
    int error = 0;
    RWNX_DBG(RWNX_FN_ENTRY_STR);

	//elem init
	elem.dma_addr = 0;

    // Build the beacon
    buf = rwnx_build_bcn(bcn, new_bcn);

    if (!buf)
        return -ENOMEM;

    //rwnx_data_dump((char*)__func__, buf, bcn->len);

    rwnx_send_bcn(rwnx_hw, buf, vif->vif_index, bcn->len);

    // Forward the information to the LMAC
    error = rwnx_send_bcn_change(rwnx_hw, vif->vif_index, elem.dma_addr,
                                 bcn->len, bcn->head_len, bcn->tim_len, NULL);

    return error;
}




int aicwf_channel_switch(struct rwnx_hw *rwnx_hw, int freq){
    
    struct wiphy *wiphy = NULL;
    struct net_device *dev = NULL;
    int index = 0;
    struct rwnx_vif *rwnx_vif = NULL;
    struct cfg80211_csa_settings *csa_settings = NULL;
    
    AICWFDBG(LOGTRACE, "%s enter\r\n", __func__);

    if(freq == 0){
        AICWFDBG(LOGINFO, "%s freq = 0 return \r\n", __func__);
        return 0;
    }
//find vif of ap    
    for(index = 0;index < (NX_VIRT_DEV_MAX + NX_REMOTE_STA_MAX); index++){
        rwnx_vif = rwnx_hw->vif_table[index]; 
        if(rwnx_vif != NULL && rwnx_vif->ap.aicwf_ch_follow.bcn != NULL){
            AICWFDBG(LOGINFO, "%s found vif of ap %d %p\r\n", __func__, index, rwnx_vif->ap.aicwf_ch_follow.bcn);
			break;
        }else{
            AICWFDBG(LOGINFO, "%s cookie_buf null %d\r\n", __func__, index);
            rwnx_vif = NULL;
        }
    }
    
    if(rwnx_vif == NULL){
        AICWFDBG(LOGINFO, "%s not found vif of ap\r\n", __func__);
        return 0;
    }

    dev = rwnx_vif->ndev;
    wiphy = priv_to_wiphy(rwnx_hw);
//create cfg80211_csa_settings
    csa_settings = &rwnx_vif->ap.aicwf_ch_follow.csa_settings;

    aicwf_set_csa_settings(rwnx_vif, freq, csa_settings);
    
    AICWFDBG(LOGDEBUG, "%s n_ofst_bcn:%d ofst_bcn:%d\r\n", 
        __func__,
        csa_settings->n_counter_offsets_beacon, 
        csa_settings->counter_offsets_beacon[0]);

    rwnx_cfg80211_channel_switch(wiphy, dev, csa_settings);

    //waiting for csa complete
    mdelay(2*CSA_COUNT * BCN_INTERVAL);

    aicwf_cfg80211_change_beacon(wiphy, dev, &csa_settings->beacon_after);


    if(csa_settings->beacon_csa.head){
        vfree(csa_settings->beacon_csa.head);
        vfree(csa_settings->beacon_csa.tail);
    }

    if(csa_settings->beacon_after.head){
        vfree(csa_settings->beacon_after.head);
        vfree(csa_settings->beacon_after.tail);
    }
    
    return 0;
}

int aicwf_find_sta_channel(struct rwnx_hw *rwnx_hw){
    int index = 0;
    struct rwnx_vif *rwnx_vif = NULL;
    
    for(index = 0;index < (NX_VIRT_DEV_MAX + NX_REMOTE_STA_MAX); index++){
        rwnx_vif = rwnx_hw->vif_table[index]; 
        if(rwnx_vif && atomic_read(&rwnx_vif->drv_conn_state) == RWNX_DRV_STATUS_CONNECTED){
            rwnx_vif = rwnx_hw->vif_table[index];
            break;
        }
        rwnx_vif = NULL;
    }
    
    if(!rwnx_vif){
        AICWFDBG(LOGINFO, "%s no any sta connected \r\n", __func__);
        return 0;
    }
    
    return rwnx_vif->sta.ap->center_freq;
}

void aicwf_init_ap_bcn_info(struct rwnx_vif *rwnx_vif, char* bcn, int bcn_len, struct cfg80211_ap_settings *settings){
    struct cfg80211_ap_settings *tmp_settings = NULL;
    struct ieee80211_channel *tmp_chan = NULL;
    
    AICWFDBG(LOGTRACE, "%s enter rwnx_vif:%p ecsa ver:2.0\r\n", __func__, rwnx_vif);
    
//    rwnx_vif->ap.aicwf_ch_follow = (struct aicwf_ch_follow *)vmalloc(sizeof(struct aicwf_ch_follow));
    rwnx_vif->ap.aicwf_ch_follow.bcn = (char*)vmalloc(sizeof(char) * bcn_len);

    rwnx_vif->ap.aicwf_ch_follow.bcn_len = bcn_len;
    memset(rwnx_vif->ap.aicwf_ch_follow.bcn, 0, bcn_len);
    memcpy(rwnx_vif->ap.aicwf_ch_follow.bcn, bcn, bcn_len);
    //rwnx_data_dump((char*)__func__, bcn, bcn_len);

    rwnx_vif->ap.aicwf_ch_follow.settings = *settings;
}

void aicwf_deinit_ap_bcn_info(struct rwnx_vif *rwnx_vif){
    AICWFDBG(LOGTRACE, "%s enter rwnx_vif:%p\r\n", __func__, rwnx_vif);

    vfree(rwnx_vif->ap.aicwf_ch_follow.bcn);
    //vfree(rwnx_vif->ap.aicwf_ch_follow);
    rwnx_vif->ap.aicwf_ch_follow.bcn = NULL;
    //rwnx_vif->ap.aicwf_ch_follow = NULL;

}

