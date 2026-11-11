#include "App.h"

#include <stdlib.h>

#include "fmi3LsBusUtilEthernet.h"

#include "Logging.h"


/**
 * \brief Identifies variables of this FMU with their value references.
 */
typedef enum
{
    FMU_VAR_NODE1_RX_DATA = 0,
    FMU_VAR_NODE1_TX_DATA = 1,
    FMU_VAR_NODE1_RX_CLOCK = 2,
    FMU_VAR_NODE1_TX_CLOCK = 3,

    FMU_VAR_NODE2_RX_DATA = 4,
    FMU_VAR_NODE2_TX_DATA = 5,
    FMU_VAR_NODE2_RX_CLOCK = 6,
    FMU_VAR_NODE2_TX_CLOCK = 7,

    FMU_VAR_SIMULATION_TIME = 1024
} FmuVariables;


enum { FrameQueueSize = 128 /**< The maximum size of the frame queue for a single node. */ };


/**
 * \brief Describes a single frame queued to be transmitted.
 */
typedef struct
{
    fmi3LsBusEthernetMacAddressOctet DestinationAddress[6];
    fmi3LsBusEthernetMacAddressOctet SourceAddress[6];
    fmi3LsBusEthernetStartDelimiter StartDelimiter;
    fmi3LsBusEthernetTypeOrLength TypeOrLength;
    fmi3LsBusEthernetDataLength DataLength;
    fmi3Byte Data[1500];
} FrameQueueEntry;


/**
 * \brief A queue for frames transmitted by a single node.
 * \note This is implemented as a ring buffer.
 */
typedef struct
{
    FrameQueueEntry Entries[FrameQueueSize];
    fmi3UInt8 WritePos;
    fmi3UInt8 ReadPos;
} FrameQueue;


#define FRAME_QUEUE_INCREMENT(i, n) (((i) + 1) % (n))
#define FRAME_QUEUE_DECREMENT(i, n) ((i) > 0 ? (i)-1 : (n)-1)


/**
 * \brief Type identifying bus nodes.
 */
typedef fmi3UInt32 NodeIdType;


enum { NumNodes = 2 /**< Number of terminals for attaching nodes to this bus simulation. */ };


/**
 * \brief Data for a single terminal of this bus FMU.
 */
typedef struct
{
    fmi3Byte RxBuffer[2048];
    fmi3LsBusUtilBufferInfo RxBufferInfo;
    fmi3Clock RxClock;

    fmi3Byte TxBuffer[2048];
    fmi3LsBusUtilBufferInfo TxBufferInfo;
    fmi3Clock TxClock;

    fmi3IntervalQualifier TxClockQualifier;

    FrameQueue FrameQueue;

    fmi3UInt32 BaudRate;
} NodeData;


/**
 * \brief Instance-specific data of this FMU.
 */
struct AppType
{
    fmi3UInt32 BusBaudRate; /**< Current baud rate of the simulated bus. When set to 0, bus communication is disabled. */

    NodeData Nodes[NumNodes];

    fmi3UInt64 TxClockCounter;
    fmi3UInt64 TxClockResolution;

    bool TxClockSet;
    bool DiscreteStatesEvaluated;
    fmi3Float64 SimulationTime;
};


/**
 * \brief Enqueues a frame in this queue.
 * \param queue The queue.
 * \param transmitOp A transmit operation to enqueue.
 * \return Whether the frame could be successfully enqueued.
 */
static bool FrameQueue_Enqueue(FrameQueue* queue, const fmi3LsBusEthernetOperationTransmit* transmitOp)
{
    if (FRAME_QUEUE_INCREMENT(queue->WritePos, FrameQueueSize) == queue->ReadPos)
    {
        return false;
    }

    memcpy(queue->Entries[queue->WritePos].DestinationAddress, transmitOp->destinationAddress, 6);
    memcpy(queue->Entries[queue->WritePos].SourceAddress, transmitOp->sourceAddress, 6);
    queue->Entries[queue->WritePos].StartDelimiter = transmitOp->startDelimiter;
    queue->Entries[queue->WritePos].TypeOrLength = transmitOp->typeOrLength;
    queue->Entries[queue->WritePos].DataLength = transmitOp->dataLength;

    memcpy(queue->Entries[queue->WritePos].Data, transmitOp->data, transmitOp->dataLength);

    queue->WritePos = FRAME_QUEUE_INCREMENT(queue->WritePos, FrameQueueSize);

    return true;
}

/**
 * \brief Returns the frame at the front of the queue.
 * \param queue The queue.
 * \return The frame at the front of the queue or NULL, if the queue is empty.
 */
static const FrameQueueEntry* FrameQueue_Peek(const FrameQueue* queue)
{
    if (queue->ReadPos == queue->WritePos)
    {
        return NULL;
    }

    return &queue->Entries[queue->ReadPos];
}

/**
 * \brief Removes the frame at the front of the queue.
 * \param queue The queue.
 * \return The frame at the front of the queue or NULL, if the queue is empty.
 */
static const FrameQueueEntry* FrameQueue_Pop(FrameQueue* queue)
{
    if (queue->ReadPos == queue->WritePos)
    {
        return NULL;
    }

    const FrameQueueEntry* entry = &queue->Entries[queue->ReadPos];
    queue->ReadPos = FRAME_QUEUE_INCREMENT(queue->ReadPos, FrameQueueSize);
    return entry;
}


AppType* App_Instantiate(void)
{
    AppType* app = calloc(1, sizeof(AppType));
    if (app == NULL)
    {
        return NULL;
    }

    // Initialize transmit and receive buffers and other node data
    for (NodeIdType i = 0; i < NumNodes; i++)
    {
        FMI3_LS_BUS_BUFFER_INFO_INIT(&app->Nodes[i].RxBufferInfo, app->Nodes[i].RxBuffer,
                                     sizeof(app->Nodes[i].RxBuffer));
        FMI3_LS_BUS_BUFFER_INFO_INIT(&app->Nodes[i].TxBufferInfo, app->Nodes[i].TxBuffer,
                                     sizeof(app->Nodes[i].TxBuffer));

        app->Nodes[i].TxClockQualifier = fmi3IntervalNotYetKnown;
    }

    app->SimulationTime = 0.0;
    return app;
}


void App_Free(AppType* instance)
{
    free(instance);
}


bool App_DoStep(FmuInstance* instance, fmi3Float64 currentTime, fmi3Float64 targetTime)
{
    instance->App->SimulationTime = targetTime;
    /* Return whether event mode is needed */
    return false;
}


/**
 * \brief Finds the next frame to be transmitted on the simulated Ethernet cluster.
 *
 * \param[in] instance The FMU instance.
 * \param[out] nextFrame The next frame to be transmitted.
 * \param[out] originator The ID of the node transmitting the frame.
 * \return Whether a frame to be transmitted could be found.
 */
static bool App_GetNextFrame(const FmuInstance* instance, const FrameQueueEntry** nextFrame, NodeIdType* originator)
{
    *nextFrame = NULL;
    for (NodeIdType i = 0; i < NumNodes; i++)
    {
        const FrameQueueEntry* queueTop = FrameQueue_Peek(&instance->App->Nodes[i].FrameQueue);
        if (queueTop != NULL && *nextFrame == NULL)
        {
            *nextFrame = queueTop;
            *originator = i;
        }
    }
    return *nextFrame != NULL;
}


void App_EvaluateDiscreteStates(FmuInstance* instance)
{
    if (instance->App->DiscreteStatesEvaluated)
    {
        return;
    }

    // Process received frames for each node
    for (NodeIdType i = 0; i < NumNodes; i++)
    {
        if (instance->App->Nodes[i].RxClock == fmi3ClockActive)
        {
            // Read all bus operations from the RX buffer
            fmi3LsBusOperationHeader* operation = NULL;
            while (FMI3_LS_BUS_READ_NEXT_OPERATION(&instance->App->Nodes[i].RxBufferInfo, operation))
            {
                if (operation->opCode == FMI3_LS_BUS_ETHERNET_OP_TRANSMIT)
                {
                    const fmi3LsBusEthernetOperationTransmit* transmitOp = (fmi3LsBusEthernetOperationTransmit*)operation;
                    LogFmuMessage(instance, fmi3OK, "Info", "Received Ethernet frame of length %u from node %u",
                                  transmitOp->dataLength, i + 1);
                    FrameQueue_Enqueue(&instance->App->Nodes[i].FrameQueue, transmitOp);
                }
            }

            // Deactivate RX clock and clear RX buffer since all operations should have been processed
            instance->App->Nodes[i].RxClock = fmi3ClockInactive;
            FMI3_LS_BUS_BUFFER_INFO_RESET(&instance->App->Nodes[i].RxBufferInfo);
        }
    }

    // This demo simulates a 100 Mbit/s segment
    instance->App->BusBaudRate = 100000000;

    // Transmit frames
    if (instance->App->Nodes[0].TxClock == fmi3ClockActive && instance->App->Nodes[1].TxClock == fmi3ClockActive)
    {
        const FrameQueueEntry* nextFrame;
        NodeIdType nextFrameOriginator;
        if (App_GetNextFrame(instance, &nextFrame, &nextFrameOriginator))
        {
            FrameQueue_Pop(&instance->App->Nodes[nextFrameOriginator].FrameQueue);

            for (NodeIdType i = 0; i < NumNodes; i++)
            {
                // The originator of the frame receives a confirm, everyone else receives the frame
                if (i == nextFrameOriginator)
                {
                    LogFmuMessage(instance, fmi3OK, "Trace", "Sending confirmation for Ethernet frame of length %u to node %u",
                                  nextFrame->DataLength, i + 1);
                    FMI3_LS_BUS_ETHERNET_CREATE_OP_CONFIRM(&instance->App->Nodes[i].TxBufferInfo);
                }
                else
                {
                    FMI3_LS_BUS_ETHERNET_CREATE_OP_TRANSMIT(&instance->App->Nodes[i].TxBufferInfo, nextFrame->StartDelimiter, 0,
                                                            FMI3_LS_BUS_TRUE, nextFrame->DestinationAddress,
                                                            nextFrame->SourceAddress, nextFrame->TypeOrLength,
                                                            nextFrame->DataLength, nextFrame->Data);
                    LogFmuMessage(instance, fmi3OK, "Trace", "Sending Ethernet frame of length %u to node %u",
                                  nextFrame->DataLength, i + 1);
                }
            }
        }
        else
        {
            LogFmuMessage(instance, fmi3Warning, "Warning",
                          "TX clock has been triggered but no frames to transmit.");
        }

        // Reset the TX clock state
        instance->App->Nodes[0].TxClockQualifier = fmi3IntervalNotYetKnown;
        instance->App->Nodes[1].TxClockQualifier = fmi3IntervalNotYetKnown;
        instance->App->TxClockSet = false;
    }
    else if (instance->App->Nodes[0].TxClock == fmi3ClockActive || instance->App->Nodes[1].TxClock == fmi3ClockActive)
    {
        // Since both TX countdown clocks are reporting the same intervals, they should trigger in the same instant
        LogFmuMessage(instance, fmi3Error, "Error",
                      "TX clocks for nodes ticked independently, this is not supported by this FMU.");
    }

    // Check that the next transmit interval has not already been set, otherwise we may postpone it by accident.
    if (!instance->App->TxClockSet)
    {
        // Schedule next transmission
        const FrameQueueEntry* nextFrame;
        NodeIdType nextFrameOriginator;
        if (App_GetNextFrame(instance, &nextFrame, &nextFrameOriginator))
        {
            // Set the TxClock interval based on the transmission time of the frame to simulate transmission timing behaviour. 
            instance->App->Nodes[0].TxClockQualifier = fmi3IntervalChanged;
            instance->App->Nodes[1].TxClockQualifier = fmi3IntervalChanged;
            instance->App->TxClockCounter = 8 * ((fmi3UInt64)nextFrame->DataLength + 26); /* Preamble, addresses, type and CRC around the data */
            instance->App->TxClockResolution = instance->App->BusBaudRate;
            instance->App->TxClockSet = true;
        }
    }

    instance->App->DiscreteStatesEvaluated = true;
}


void App_UpdateDiscreteStates(FmuInstance* instance)
{
    if ((instance->App->Nodes[0].TxClock == fmi3ClockActive || instance->App->Nodes[1].TxClock == fmi3ClockActive) &&
        !instance->App->DiscreteStatesEvaluated)
    {
        LogFmuMessage(instance, fmi3Warning, "Warning",
                      "Discrete states should have been evaluated as part of fmi3EvaluateDiscreteStates or fmi3GetBinary");
    }
    else if (!instance->App->DiscreteStatesEvaluated)
    {
        App_EvaluateDiscreteStates(instance);
    }

    // Deactivate all TX clocks and clear TX buffers
    instance->App->Nodes[0].TxClock = fmi3ClockInactive;
    FMI3_LS_BUS_BUFFER_INFO_RESET(&instance->App->Nodes[0].TxBufferInfo);
    instance->App->Nodes[1].TxClock = fmi3ClockInactive;
    FMI3_LS_BUS_BUFFER_INFO_RESET(&instance->App->Nodes[1].TxBufferInfo);

    instance->App->DiscreteStatesEvaluated = false;
}


bool App_SetBoolean(FmuInstance* instance, fmi3ValueReference valueReference, fmi3Boolean value)
{
    return false;
}


bool App_SetFloat64(FmuInstance* instance, fmi3ValueReference valueReference, fmi3Float64 value)
{
    (void)instance;
    (void)valueReference;
    (void)value;
    return false;
}

bool App_GetFloat64(FmuInstance* instance, fmi3ValueReference valueReference, fmi3Float64* value)
{
    if (valueReference == FMU_VAR_SIMULATION_TIME)
    {
        *value = instance->App->SimulationTime;
        return true;
    }

    return false;
}

bool App_SetBinary(FmuInstance* instance, fmi3ValueReference valueReference, fmi3Binary value, size_t valueLength)
{
    if (instance->App->DiscreteStatesEvaluated)
    {
        LogFmuMessage(instance, fmi3Error, "Error",
                      "Discrete states have already been evaluated, cannot set input variable");
        return false;
    }

    if (valueReference == FMU_VAR_NODE1_RX_DATA)
    {
        LogFmuMessage(instance, fmi3OK, "Trace", "Set node 1 RX buffer of %llu bytes", valueLength);
        FMI3_LS_BUS_BUFFER_WRITE(&instance->App->Nodes[0].RxBufferInfo, value, valueLength);
        return true;
    }

    if (valueReference == FMU_VAR_NODE2_RX_DATA)
    {
        LogFmuMessage(instance, fmi3OK, "Trace", "Set node 2 RX buffer of %llu bytes", valueLength);
        FMI3_LS_BUS_BUFFER_WRITE(&instance->App->Nodes[1].RxBufferInfo, value, valueLength);
        return true;
    }

    return false;
}


bool App_GetBinary(FmuInstance* instance, fmi3ValueReference valueReference, fmi3Binary* value, size_t* valueLength)
{
    if ((valueReference == FMU_VAR_NODE1_TX_DATA || valueReference == FMU_VAR_NODE2_TX_DATA) &&
        !instance->App->DiscreteStatesEvaluated)
    {
        App_EvaluateDiscreteStates(instance);
    }

    if (valueReference == FMU_VAR_NODE1_TX_DATA)
    {
        *value = FMI3_LS_BUS_BUFFER_START(&instance->App->Nodes[0].TxBufferInfo);
        *valueLength = FMI3_LS_BUS_BUFFER_LENGTH(&instance->App->Nodes[0].TxBufferInfo);
        LogFmuMessage(instance, fmi3OK, "Trace", "Get node 1 TX buffer of %llu bytes", *valueLength);
        return true;
    }

    if (valueReference == FMU_VAR_NODE2_TX_DATA)
    {
        *value = FMI3_LS_BUS_BUFFER_START(&instance->App->Nodes[1].TxBufferInfo);
        *valueLength = FMI3_LS_BUS_BUFFER_LENGTH(&instance->App->Nodes[1].TxBufferInfo);
        LogFmuMessage(instance, fmi3OK, "Trace", "Get node 2 TX buffer of %llu bytes", *valueLength);
        return true;
    }

    return false;
}


bool App_SetClock(FmuInstance* instance, fmi3ValueReference valueReference, fmi3Clock value)
{
    if (instance->App->DiscreteStatesEvaluated)
    {
        LogFmuMessage(instance, fmi3Error, "Error",
                      "Discrete states have already been evaluated, cannot set input variable");
        return false;
    }

    if (valueReference == FMU_VAR_NODE1_RX_CLOCK)
    {
        LogFmuMessage(instance, fmi3OK, "Trace", "Set node 1 RX clock to %u", value);
        instance->App->Nodes[0].RxClock = value;
        return true;
    }

    if (valueReference == FMU_VAR_NODE1_TX_CLOCK)
    {
        LogFmuMessage(instance, fmi3OK, "Trace", "Set node 1 TX clock to %u", value);
        instance->App->Nodes[0].TxClock = value;
        return true;
    }

    if (valueReference == FMU_VAR_NODE2_RX_CLOCK)
    {
        LogFmuMessage(instance, fmi3OK, "Trace", "Set node 2 RX clock to %u", value);
        instance->App->Nodes[1].RxClock = value;
        return true;
    }

    if (valueReference == FMU_VAR_NODE2_TX_CLOCK)
    {
        LogFmuMessage(instance, fmi3OK, "Trace", "Set node 2 TX clock to %u", value);
        instance->App->Nodes[1].TxClock = value;
        return true;
    }

    return false;
}


bool App_GetClock(FmuInstance* instance, fmi3ValueReference valueReference, fmi3Clock* value)
{
    return false;
}


bool App_GetIntervalFraction(FmuInstance* instance,
                             fmi3ValueReference valueReference,
                             fmi3UInt64* counter,
                             fmi3UInt64* resolution,
                             fmi3IntervalQualifier* qualifier)
{
    if (valueReference == FMU_VAR_NODE1_TX_CLOCK || valueReference == FMU_VAR_NODE2_TX_CLOCK)
    {
        const NodeIdType node = valueReference == FMU_VAR_NODE1_TX_CLOCK ? 0 : 1;

        *qualifier = instance->App->Nodes[node].TxClockQualifier;
        if (instance->App->Nodes[node].TxClockQualifier == fmi3IntervalChanged)
        {
            *counter = instance->App->TxClockCounter;
            *resolution = instance->App->TxClockResolution;
            instance->App->Nodes[node].TxClockQualifier = fmi3IntervalUnchanged;
        }
        return true;
    }

    return false;
}
