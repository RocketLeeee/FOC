#include "FOC_Control.h"

HFI_Cal				HFI = HFI_DEFAULTS;

//HFI�Ƕȼ���
void HFI_Angle_Cale(p_HFI pv)
{
    //��ȡ��Ƶ��������
    pv->ialpha_h_last = pv->ialpha_h;
    pv->ibeta_h_last = pv->ibeta_h;

    pv->ialpha_h = (CLARKE_ICurr.Alpha - pv->Ialpha_last)*0.5f;
    pv->ibeta_h = (CLARKE_ICurr.Beta - pv->Ibeta_last)*0.5f;
    pv->ialpha_f = (CLARKE_ICurr.Alpha + pv->Ialpha_last)*0.5f;
    pv->ibeta_f = (CLARKE_ICurr.Beta + pv->Ibeta_last)*0.5f;

    pv->Ialpha_last = CLARKE_ICurr.Alpha;
    pv->Ibeta_last = CLARKE_ICurr.Beta;

    pv->SIGN = -Sign(pv->Uin);

    //������
    pv->Ialpha_h = (pv->ialpha_h - pv->ialpha_h_last)*pv->SIGN;
    pv->Ibeta_h = (pv->ibeta_h - pv->ibeta_h_last)*pv->SIGN;

//	pv->theta = my_atan2(pv->Ialpha_h, pv->Ibeta_h);
    PLL_Cale((p_PLL)&PLL_HFI_Para, -pv->Ibeta_h, pv->Ialpha_h);
}
//��ʼ�Ƕ�ʶ��
bool 	HFI_Uin_flag;

void HFI_Init_Theta(void)
{
    static u16 		HFI_Clock = 0;
    static float 	Sum_Id1 = 0;
    static float 	Sum_Id2 = 0;

    if(HFI_Init_Angle_flag == 0)
        HFI_Clock ++;
    HFI_Uin_flag = !HFI_Uin_flag;
//	HFI_Angle_Cale((p_HFI)&HFI);
    //��ȡ��Ƶ��������
    HFI.Idf = (PARK_PCurr.Ds + HFI.Id_last)*0.5f;
    HFI.Iqf = (PARK_PCurr.Qs + HFI.Iq_last)*0.5f;
//	HFI.Idf = HFI.Idf*LPF_HFI_I_B + HFI.Ids*LPF_HFI_I_A;
//	HFI.Iqf = HFI.Iqf*LPF_HFI_I_B + HFI.Iqs*LPF_HFI_I_A;
    //��ȡ��Ƶ��������
    HFI.Idh = (PARK_PCurr.Ds - HFI.Id_last)*0.5f;

    HFI.Id_last = PARK_PCurr.Ds;
    HFI.Iq_last = PARK_PCurr.Qs;

    if(HFI_Clock < 400)									//20ms��ʶ��ĳ�ʼ��Ƕ�����
    {
        pi_id.Ref = 0;
        pi_id.Fbk = HFI.Idf;
        PI_Controller((M_PI_Control)&pi_id);
//		pi_id.OutF = pi_id.OutF*LPF_HFI_B + pi_id.Out*LPF_HFI_A;
    }
    else if(HFI_Clock == 400)						//��ʼ��Ƕȸ�ֵ
    {
        HFI.theta_Init = PLL_HFI_Para.Theta;		//��ʼ�Ƕȸ�ֵ
        pi_id.Ref = 0;
        pi_id.Fbk = HFI.Idf;
        PI_Controller((M_PI_Control)&pi_id);
//		pi_id.OutF = pi_id.OutF*LPF_HFI_B + pi_id.Out*LPF_HFI_A;
    }
    else if((HFI_Clock > 400) && (HFI_Clock <= 600))			//10ms,Idƫ�õ���ע��
    {
        pi_id.Ref = HFI_Id_offset;
        pi_id.Fbk = HFI.Idf;
        PI_Controller((M_PI_Control)&pi_id);
//		pi_id.OutF = pi_id.OutF*LPF_HFI_B + pi_id.Out*LPF_HFI_A;
    }
    else if((HFI_Clock > 600) && (HFI_Clock<=610))			//�ۼ� ��Ƶ��������*Id_offset
    {
        pi_id.Ref = HFI_Id_offset;
        pi_id.Fbk = HFI.Idf;
        PI_Controller((M_PI_Control)&pi_id);
//		pi_id.OutF = pi_id.OutF*LPF_HFI_B + pi_id.Out*LPF_HFI_A;
        Sum_Id1 += my_abs(HFI.Idh*HFI_Id_offset);
    }
    else if((HFI_Clock > 610) && (HFI_Clock <= 800))		//10ms,Idƫִ��������
    {
        pi_id.Ref = 0;
        pi_id.Fbk = HFI.Idf;
        PI_Controller((M_PI_Control)&pi_id);
//		pi_id.OutF = pi_id.OutF*LPF_HFI_B + pi_id.Out*LPF_HFI_A;
    }
    else if((HFI_Clock > 800) && (HFI_Clock <= 1000))		//10ms,Id��ƫ�õ���ע��
    {
        pi_id.Ref = -HFI_Id_offset;
        pi_id.Fbk = HFI.Idf;
        PI_Controller((M_PI_Control)&pi_id);
//		pi_id.OutF = pi_id.OutF*LPF_HFI_B + pi_id.Out*LPF_HFI_A;
    }
    else if((HFI_Clock > 1000) && (HFI_Clock <= 1010))		//�ۼ� ��Ƶ��������*Id_offset
    {
        pi_id.Ref = -HFI_Id_offset;
        pi_id.Fbk = HFI.Idf;
        PI_Controller((M_PI_Control)&pi_id);
//		pi_id.OutF = pi_id.OutF*LPF_HFI_B + pi_id.Out*LPF_HFI_A;
        Sum_Id2 += my_abs(-HFI.Idh*HFI_Id_offset);
    }
    else if(HFI_Clock > 1010)															//��ʼ�Ƕ�ʶ�����������Sum_Id1&2��С�ж�������N������S��
    {
        HFI_Init_Angle_flag = 1;
        if(Sum_Id1 < Sum_Id2)																//������S�����ԽǶȽ��в���
        {
            HFI.theta_Init = PLL_HFI_Para.Theta + PI;
            if(HFI.theta_Init > PIX2)
                HFI.theta_Init -= PIX2;

//			HFI.theta = HFI.theta_Init;
            PLL_HFI_Para.Theta = HFI.theta_Init;
        }
        Sum_Id1 = 0;
        Sum_Id2 = 0;

        pi_id.Ref = 0;
        pi_id.Fbk = HFI.Idf;
        PI_Controller((M_PI_Control)&pi_id);
//		pi_id.OutF = pi_id.OutF*LPF_HFI_B + pi_id.Out*LPF_HFI_A;
        HFI_Clock = 0;
    }

    //ע��ĸ�Ƶ������ѹ
    if(HFI_Uin_flag)
        HFI.Uin = HFI_Uin_offset;
    else
        HFI.Uin = -HFI_Uin_offset;

    //IPARK����
    IPARK_PVdq.Theta = PLL_HFI_Para.Theta;
    IPARK_PVdq.Qs = 0;
    IPARK_PVdq.Ds = pi_id.Out + HFI.Uin;				//d���Ƶ����ע��
    IPARK_Cale((M_IPARK)&IPARK_PVdq);
}

//HFI�ٶȱջ�
void HFI_Speed_Closeloop(void)
{
    float ISpeed_Ref_EX = 0.0f;
    float outMax_V;

    Speed_Ref_GXieLv.XieLv_Grad = Speed_Ref_OD ;   		//�����ٶȵ��ݶ�ֵ
    Speed_Ref_GXieLv.Grad_Timer = Speed_Ref_Timer;    //�����ٶȵ��ݶ�ʱ��
    Speed_Ref_GXieLv.XieLv_X = HFI_Speed;							//�����ݶ����ޣ����ٶȻ�Ŀ���ٶ�

    if(HFI_Init_Angle_flag)
    {
        Speed_Ref_GXieLv.Timer_Count	++;
        if(Speed_Ref_GXieLv.Timer_Count > Speed_Ref_GXieLv.Grad_Timer)
        {
            Speed_Ref_GXieLv.Timer_Count = 0;
            Grad_XieLv((p_GXieLv)&Speed_Ref_GXieLv);				//�ݶȼ���
        }
        ISpeed_Ref_EX = Limit_Sat(Speed_Ref_GXieLv.XieLv_Y, HFI_Speed_Ref_Max, -HFI_Speed_Ref_Max);
    }

    HFI_Uin_flag =	!HFI_Uin_flag;
    //��ȡ��Ƶ��������
    HFI.Idf = (PARK_PCurr.Ds + HFI.Id_last)*0.5f;
    HFI.Iqf = (PARK_PCurr.Qs + HFI.Iq_last)*0.5f;
//	HFI.Idf = HFI.Idf*LPF_HFI_I_B + HFI.Ids*LPF_HFI_I_A;
//	HFI.Iqf = HFI.Iqf*LPF_HFI_I_B + HFI.Iqs*LPF_HFI_I_A;

    HFI.Id_last = PARK_PCurr.Ds;
    HFI.Iq_last = PARK_PCurr.Qs;

    //�ٶȻ�
    if(Speed_Cal_time == Speed_Cal_Period)
    {
        Speed_Cal_time	%= Speed_Cal_Period;

        pi_spd.Ref = ISpeed_Ref_EX*Motor.P;
        pi_spd.Fbk = PLL_HFI_Para.Omega_F/PIX2*60;
        PI_Controller((M_PI_Control)&pi_spd);												//�ٶȻ�
//		pi_spd.OutF = pi_spd.OutF*LPF_I_RUN_B + pi_spd.Out*LPF_I_RUN_A; //��·�˲������
    }

    //������
    pi_id.Ref = 0;
    pi_id.Fbk = HFI.Idf;
    PI_Controller((M_PI_Control)&pi_id);
//	pi_id.OutF = pi_id.OutF*LPF_HFI_B + pi_id.Out*LPF_HFI_A;

    //��ֹ������
    float maxVsMag_V = MaxVsMagPu * ADC_Sample_F_Para.VBUS;
    outMax_V = maxVsMag_V * maxVsMag_V -  pi_id.Out *  pi_id.Out;
    arm_sqrt_f32(outMax_V, &outMax_V);

    //Iq��ջ�
    pi_iq.Umax = 	outMax_V;
    pi_iq.Umin = -outMax_V;
    pi_iq.Ref = pi_spd.Out;
    pi_iq.Fbk = HFI.Iqf;
    PI_Controller((M_PI_Control)&pi_iq);
//	pi_iq.OutF = pi_iq.OutF*LPF_I_RUN_B + pi_iq.Out*LPF_I_RUN_A;

    //d��ע��ĸ�Ƶ������ѹ
    if(HFI_Uin_flag)
        HFI.Uin = HFI_Uin_offset;
    else
        HFI.Uin = -HFI_Uin_offset;

    //IPARK����
    IPARK_PVdq.Theta = PLL_HFI_Para.Theta;
    IPARK_PVdq.Qs = pi_iq.Out;
    IPARK_PVdq.Ds = pi_id.Out + HFI.Uin;
    IPARK_Cale((M_IPARK)&IPARK_PVdq);
}
//��ȡ��Ƶ��������
void extract_Idq_f(void)
{
    HFI.Idf = (PARK_PCurr.Ds + HFI.Id_last)*0.5f;
    HFI.Iqf = (PARK_PCurr.Qs + HFI.Iq_last)*0.5f;
//	HFI.Idf = HFI.Idf*LPF_HFI_I_B + HFI.Ids*LPF_HFI_I_A;
//	HFI.Iqf = HFI.Iqf*LPF_HFI_I_B + HFI.Iqs*LPF_HFI_I_A;

    HFI.Id_last = PARK_PCurr.Ds;
    HFI.Iq_last = PARK_PCurr.Qs;
}

//HFI�ٶȻ���ȫ�ٶ��޸п�����
void HFI_Observer(float Id, float Iq)
{
    float outMax_V;

    HFI_Uin_flag = !HFI_Uin_flag;

    //�ٶȻ�
    if(Speed_Cal_time == Speed_Cal_Period)
    {
        pi_spd.Ref = Sensorless.Speed_Ref;
        pi_spd.Fbk = Sensorless.Speed_Fbk;
        PI_Controller((M_PI_Control)&pi_spd);												//�ٶȻ�
//		pi_spd.OutF = pi_spd.OutF*LPF_I_RUN_B + pi_spd.Out*LPF_I_RUN_A; //��·�˲������
    }

    //������
    pi_id.Ref = 0;
    pi_id.Fbk = Id;
    PI_Controller((M_PI_Control)&pi_id);
//	pi_id.OutF = pi_id.OutF*LPF_HFI_B + pi_id.Out*LPF_HFI_A;

    //��ֹ������
    float maxVsMag_V = MaxVsMagPu * ADC_Sample_F_Para.VBUS;
    outMax_V = maxVsMag_V * maxVsMag_V -  pi_id.Out *  pi_id.Out;
    arm_sqrt_f32(outMax_V, &outMax_V);

    //Iq��ջ�
    pi_iq.Umax = 	outMax_V;
    pi_iq.Umin = -outMax_V;
    pi_iq.Ref = pi_spd.Out;
    pi_iq.Fbk = Iq;
    PI_Controller((M_PI_Control)&pi_iq);
//	pi_iq.OutF = pi_iq.OutF*LPF_I_RUN_B + pi_iq.Out*LPF_I_RUN_A;

    //d��ע��ĸ�Ƶ������ѹ
    if(HFI_Uin_flag)
        HFI.Uin = HFI_Uin_offset;
    else
        HFI.Uin = -HFI_Uin_offset;

    //IPARK����
		IPARK_SMO_PVdq.Theta = Sensorless.theta;
    IPARK_SMO_PVdq.Ds = pi_id.Out;
    IPARK_SMO_PVdq.Qs = pi_iq.Out;
    IPARK_Cale((M_IPARK)&IPARK_SMO_PVdq);

    //IPARK����
    IPARK_PVdq.Theta = Sensorless.theta;
    IPARK_PVdq.Qs = pi_iq.Out;
    IPARK_PVdq.Ds = pi_id.Out + HFI.Uin;
    IPARK_Cale((M_IPARK)&IPARK_PVdq);
}

//��Ƶ���񷽲�����
void HFI_Injection(void)
{
    float IF_Freq_EX = 0.0f;

    HFI_Uin_flag = !HFI_Uin_flag;
    //��ȡ��Ƶ��������
    HFI.Idf = (PARK_PCurr.Ds + HFI.Id_last)*0.5f;
    HFI.Iqf = (PARK_PCurr.Qs + HFI.Iq_last)*0.5f;

    HFI.Id_last = PARK_PCurr.Ds;
    HFI.Iq_last = PARK_PCurr.Qs;


    IF_Freq_GXieLv.XieLv_Grad = IF_F_Grad_0D1HZ ;   //����Ƶ�ʵ��ݶ�ֵ
    IF_Freq_GXieLv.Grad_Timer = IF_F_Grad_Timer;    //����Ƶ�ʵ��ݶ�ʱ��
    IF_Freq_GXieLv.XieLv_X = IF_Fre_Max;								//�����ݶ�����

    IF_Freq_GXieLv.Timer_Count ++;
    if(IF_Freq_GXieLv.Timer_Count > IF_Freq_GXieLv.Grad_Timer)
    {
        IF_Freq_GXieLv.Timer_Count = 0;
        Grad_XieLv((p_GXieLv)&IF_Freq_GXieLv);				//�ݶȼ���
    }

    IF_Freq_EX = Limit_Sat(IF_Freq_GXieLv.XieLv_Y, Motor_Freq_Max, Motor_Freq_Min );
    IF_Theta += (float)(PIX2 * IF_Freq_EX) / TIM1_Frq;
    if(IF_Theta >= PIX2)
        IF_Theta -= PIX2;

    //������
    pi_id.Ref = 0;
    pi_id.Fbk = HFI.Idf;
    PI_Controller((M_PI_Control)&pi_id);
//	pi_id.OutF = pi_id.OutF*LPF_HFI_B + pi_id.Out*LPF_HFI_A;
    //Iq��ջ�
    pi_iq.Ref = 2.0f;
    pi_iq.Fbk = HFI.Iqf;
    PI_Controller((M_PI_Control)&pi_iq);
//	pi_iq.OutF = pi_iq.OutF*LPF_I_RUN_B + pi_iq.Out*LPF_I_RUN_A;

    if(HFI_Uin_flag)
        HFI.Uin = HFI_Uin_offset;
    else
        HFI.Uin = -HFI_Uin_offset;

    //IPARK����
//	IPARK_PVdq.Theta = Motor.E_theta;
    IPARK_PVdq.Theta = IF_Theta;
    IPARK_PVdq.Qs = pi_iq.Out;
    IPARK_PVdq.Ds = pi_id.Out + HFI.Uin;
    IPARK_Cale((M_IPARK)&IPARK_PVdq);
}

